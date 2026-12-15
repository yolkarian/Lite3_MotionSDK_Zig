//! Minimal transport for the Jueying Lite3 Motion SDK.
//!
//! Pure Zig, no libc, no C++ and no vendor shared libraries. Only the wire
//! protocol in `protocol.zig` is shared with the robot firmware.
//!
//! The behaviour mirrors the original vendor library:
//!   * `Sender` sends UDP frames to 192.168.1.120:43893 by default.
//!   * `Receiver` binds 0.0.0.0:43897 and keeps the newest `RobotData`.
//!   * `Timer` provides a monotonic pacing clock without catch-up bursts.

const std = @import("std");
const linux = std.os.linux;
const protocol = @import("protocol.zig");

pub const Error = error{
    InvalidAddress,
    InvalidInterval,
    SocketCreateFailed,
    BindFailed,
    GetsocknameFailed,
    ThreadSpawnFailed,
    ClockFailed,
};

pub const MessageCallback = *const fn (code: u32, user_data: ?*anyopaque) void;

pub fn openUdpSocket() Error!linux.fd_t {
    const rc = linux.socket(linux.AF.INET, linux.SOCK.DGRAM, 0);
    return switch (linux.errno(rc)) {
        .SUCCESS => @intCast(rc),
        else => error.SocketCreateFailed,
    };
}

pub fn clearSocketError(fd: linux.fd_t) i32 {
    var err_val: i32 = 0;
    var err_len: linux.socklen_t = @sizeOf(i32);
    _ = linux.getsockopt(
        fd,
        linux.SOL.SOCKET,
        linux.SO.ERROR,
        @ptrCast(&err_val),
        &err_len,
    );
    return err_val;
}

/// Errors after which a socket is unusable. Everything else (signals, ICMP
/// errors, memory pressure) is transient and receive loops keep going.
pub fn isFatalSocketError(err: linux.E) bool {
    return switch (err) {
        .BADF, .NOTSOCK, .FAULT, .INVAL => true,
        else => false,
    };
}

/// Parses a dotted-quad IPv4 address with plain decimal octets.
pub fn parseIp4(text: []const u8) Error!linux.sockaddr.in {
    var octets: [4]u8 = undefined;
    var parts = std.mem.splitScalar(u8, text, '.');

    var index: usize = 0;
    while (parts.next()) |part| : (index += 1) {
        if (index == octets.len) return error.InvalidAddress;
        // `parseInt` alone would also accept a sign and `_` separators.
        if (part.len == 0 or part.len > 3) return error.InvalidAddress;
        for (part) |c| {
            if (!std.ascii.isDigit(c)) return error.InvalidAddress;
        }
        octets[index] = std.fmt.parseInt(u8, part, 10) catch return error.InvalidAddress;
    }
    if (index != octets.len) return error.InvalidAddress;

    return .{
        .family = @intCast(linux.AF.INET),
        // `s_addr` holds the octets in network (memory) order.
        .addr = @bitCast(octets),
        .port = 0,
    };
}

pub fn makeAddress(ip: []const u8, port: u16) Error!linux.sockaddr.in {
    var address = try parseIp4(ip);
    address.port = std.mem.nativeToBig(u16, port);
    return address;
}

fn sleepNs(nanoseconds: u64) void {
    var request = linux.timespec{
        .sec = @intCast(nanoseconds / std.time.ns_per_s),
        .nsec = @intCast(nanoseconds % std.time.ns_per_s),
    };
    while (linux.errno(linux.nanosleep(&request, &request)) == .INTR) {}
}

fn monotonicNs() Error!u64 {
    var ts: linux.timespec = undefined;
    const rc = linux.clock_gettime(.MONOTONIC, &ts);
    if (linux.errno(rc) != .SUCCESS) return error.ClockFailed;

    const secs: u64 = @intCast(ts.sec);
    const nanos: u64 = @intCast(ts.nsec);
    return secs * std.time.ns_per_s + nanos;
}

fn seconds(nanoseconds: u64) f64 {
    return @as(f64, @floatFromInt(nanoseconds)) / @as(f64, std.time.ns_per_s);
}

pub fn currentSeconds() f64 {
    return seconds(monotonicNs() catch unreachable);
}

/// Futex-backed mutex (no libc, no `std.Io`). Waiters sleep in the kernel
/// instead of spinning, so a preempted lock holder cannot starve a
/// higher-priority control thread.
pub const Mutex = struct {
    state: std.atomic.Value(u32) = .init(unlocked),

    const unlocked: u32 = 0;
    const locked: u32 = 1;
    const contended: u32 = 2;

    pub fn lock(self: *Mutex) void {
        if (self.state.cmpxchgStrong(unlocked, locked, .acquire, .monotonic) == null) return;
        while (self.state.swap(contended, .acquire) != unlocked) {
            _ = linux.futex_4arg(&self.state.raw, .{ .cmd = .WAIT, .private = true }, contended, null);
        }
    }

    pub fn unlock(self: *Mutex) void {
        if (self.state.swap(unlocked, .release) == contended) {
            _ = linux.futex_3arg(&self.state.raw, .{ .cmd = .WAKE, .private = true }, 1);
        }
    }
};

/// Serialises callback registration with callback execution.
///
/// The receive thread holds the gate while it runs callbacks. Registration
/// from another thread takes the gate, so once it returns the previous
/// callback is neither running nor called again. Registration from inside a
/// callback already holds the gate and does not lock again.
pub const CallbackGate = struct {
    mutex: Mutex = .{},
    holder: std.atomic.Value(linux.pid_t) = .init(0),

    /// Receive thread: take the gate before running callbacks.
    pub fn enter(self: *CallbackGate) void {
        self.mutex.lock();
        self.holder.store(linux.gettid(), .monotonic);
    }

    pub fn leave(self: *CallbackGate) void {
        self.holder.store(0, .monotonic);
        self.mutex.unlock();
    }

    /// Registration: returns whether the gate was taken; pass it to `unlockUpdate`.
    pub fn lockUpdate(self: *CallbackGate) bool {
        if (self.holder.load(.monotonic) == linux.gettid()) return false;
        self.mutex.lock();
        return true;
    }

    pub fn unlockUpdate(self: *CallbackGate, taken: bool) void {
        if (taken) self.mutex.unlock();
    }
};

pub const Sender = struct {
    fd: linux.fd_t,
    destination: linux.sockaddr.in,
    /// Clip `sendCmd` position targets to `protocol.joint_pos_lower/upper`
    /// whenever `kp != 0`. On by default; set to `false` to send unchanged.
    clip_joint_limits: bool = true,
    /// Last `sendto` result; failures are logged only when it changes.
    last_send_error: linux.E = .SUCCESS,

    pub fn initWithAddress(destination: linux.sockaddr.in) Error!Sender {
        const fd = try openUdpSocket();
        return .{ .fd = fd, .destination = destination };
    }

    pub fn init(ip: []const u8, port: u16) Error!Sender {
        return initWithAddress(try makeAddress(ip, port));
    }

    pub fn initDefault() Error!Sender {
        return init(protocol.default_ip, protocol.default_port);
    }

    pub fn deinit(self: *Sender) void {
        _ = linux.close(self.fd);
    }

    fn sendFrame(
        self: *Sender,
        code: u32,
        argument: u32,
        kind: protocol.CommandType,
        payload: []const u8,
    ) void {
        var buffer: [protocol.header_size + protocol.max_payload]u8 = undefined;
        const frame = protocol.encodeFrame(&buffer, code, argument, kind, payload) catch return;
        const rc = linux.sendto(
            self.fd,
            frame.ptr,
            frame.len,
            0,
            @ptrCast(&self.destination),
            @sizeOf(linux.sockaddr.in),
        );
        const err = linux.errno(rc);
        if (err != .SUCCESS and err != self.last_send_error) {
            std.log.err("Lite3 sendto failed: {s}", .{@tagName(err)});
        }
        self.last_send_error = err;
    }

    fn sendParameters(self: *Sender, code: u32, payload: []const u8) void {
        self.sendFrame(code, @intCast(payload.len), .multi_value, payload);
    }

    fn sendValue(self: *Sender, code: u32, value: u32) void {
        self.sendFrame(code, value, .single_value, &.{});
    }

    /// Sends `cmd`. For joints with `kp != 0`, position targets are clipped to
    /// the Lite3 joint limits unless `clip_joint_limits` is false.
    pub fn sendCmd(self: *Sender, cmd: *const protocol.RobotCmd) void {
        if (!self.clip_joint_limits) {
            self.sendParameters(protocol.cmd_send_cmd, std.mem.asBytes(cmd));
            return;
        }
        var clipped = cmd.*;
        clipped.clipJointLimits();
        self.sendParameters(protocol.cmd_send_cmd, std.mem.asBytes(&clipped));
    }

    pub fn controlGet(self: *Sender, mode: protocol.ControlMode) void {
        switch (mode) {
            .robot => {
                // Match the vendor library byte for byte: enter damping
                // protection (kd = 5.0 on all 12 joints, every other field
                // zero, no limit clipping) for two seconds before releasing
                // control back to the onboard controller.
                var damping_command = std.mem.zeroes(protocol.RobotCmd);
                for (&damping_command.joint_cmd) |*joint| {
                    joint.kd = 5.0;
                }
                self.sendParameters(protocol.cmd_send_cmd, std.mem.asBytes(&damping_command));
                sleepNs(2 * std.time.ns_per_s);
                self.sendValue(protocol.cmd_release_control, 0);
            },
            .sdk => self.sendValue(protocol.cmd_acquire_control, 0),
        }
    }

    pub fn allJointBackZero(self: *Sender) void {
        self.sendValue(protocol.cmd_all_joint_back_zero, 0);
    }

    pub fn robotStateInit(self: *Sender) void {
        self.sendValue(protocol.cmd_all_joint_back_zero, 0);
        sleepNs(7 * std.time.ns_per_s);
        self.sendValue(protocol.cmd_acquire_control, 0);
        // Vendor compat: the vendor sends 0x114 twice; the duplicate is kept.
        self.sendValue(protocol.cmd_acquire_control, 0);
    }

    pub fn setCmd(self: *Sender, code: u32, value: u32) void {
        self.sendValue(code, value);
    }
};

pub const Receiver = struct {
    fd: linux.fd_t,
    thread: ?std.Thread = null,
    running: std.atomic.Value(bool) = .init(false),
    /// Protects `state` between the receive thread and readers.
    state_mutex: Mutex = .{},
    state: protocol.RobotData = std.mem.zeroes(protocol.RobotData),
    /// Guards `callback` / `user_data` against their execution.
    callback_gate: CallbackGate = .{},
    callback: ?MessageCallback = null,
    user_data: ?*anyopaque = null,

    pub fn initOn(ip: []const u8, port: u16) Error!Receiver {
        const address = try makeAddress(ip, port);
        const fd = try openUdpSocket();
        errdefer _ = linux.close(fd);

        const rc = linux.bind(fd, @ptrCast(&address), @sizeOf(linux.sockaddr.in));
        if (linux.errno(rc) != .SUCCESS) return error.BindFailed;

        return .{ .fd = fd };
    }

    pub fn init() Error!Receiver {
        return initOn("0.0.0.0", protocol.receive_port);
    }

    pub fn boundPort(self: *const Receiver) Error!u16 {
        var bound: linux.sockaddr.in = undefined;
        var length: linux.socklen_t = @sizeOf(linux.sockaddr.in);
        const rc = linux.getsockname(self.fd, @ptrCast(&bound), &length);
        if (linux.errno(rc) != .SUCCESS) return error.GetsocknameFailed;
        return std.mem.bigToNative(u16, bound.port);
    }

    pub fn deinit(self: *Receiver) void {
        self.running.store(false, .release);
        if (self.thread) |thread| {
            thread.join();
            self.thread = null;
        }
        _ = linux.close(self.fd);
    }

    /// Sets the callback run on the receive thread for every state packet.
    /// Works before or after `start()`, also from inside a callback. Once it
    /// returns, the previous callback is not running and will not run again.
    pub fn registerCallback(
        self: *Receiver,
        callback: ?MessageCallback,
        user_data: ?*anyopaque,
    ) void {
        const taken = self.callback_gate.lockUpdate();
        defer self.callback_gate.unlockUpdate(taken);

        self.callback = callback;
        self.user_data = user_data;
    }

    /// Starts the receive thread. The `Receiver` must not be moved afterwards.
    pub fn start(self: *Receiver) Error!void {
        if (self.thread != null) return;
        self.running.store(true, .release);
        self.thread = std.Thread.spawn(.{}, receiveLoop, .{self}) catch {
            self.running.store(false, .release);
            return error.ThreadSpawnFailed;
        };
    }

    /// Returns a consistent copy of the newest robot state.
    pub fn getState(self: *Receiver) protocol.RobotData {
        self.state_mutex.lock();
        defer self.state_mutex.unlock();
        return self.state;
    }

    fn publish(self: *Receiver, state: protocol.RobotData) void {
        self.state_mutex.lock();
        defer self.state_mutex.unlock();
        self.state = state;
    }

    fn handlePacket(self: *Receiver, packet: []const u8) void {
        const frame = protocol.decodeFrame(packet) orelse return;
        if (frame.code != protocol.cmd_state_update) return;
        const state = protocol.decodeRobotData(frame) orelse return;

        self.publish(state);

        self.callback_gate.enter();
        defer self.callback_gate.leave();
        if (self.callback) |cb| cb(frame.code, self.user_data);
    }

    fn receiveLoop(self: *Receiver) void {
        var buffer: [protocol.header_size + protocol.max_payload]u8 = undefined;

        while (self.running.load(.acquire)) {
            var poll_fds = [_]linux.pollfd{.{
                .fd = self.fd,
                .events = linux.POLL.IN,
                .revents = 0,
            }};
            const poll_rc = linux.poll(&poll_fds, 1, 100);
            switch (linux.errno(poll_rc)) {
                .SUCCESS => {},
                else => |err| if (isFatalSocketError(err)) return logStop(err) else continue,
            }
            if (poll_rc == 0) continue;
            if (poll_fds[0].revents & linux.POLL.NVAL != 0) return logStop(.BADF);
            if (poll_fds[0].revents & linux.POLL.IN == 0) {
                if (poll_fds[0].revents & (linux.POLL.ERR | linux.POLL.HUP) != 0) {
                    _ = clearSocketError(self.fd);
                }
                continue;
            }

            const rc = linux.recvfrom(self.fd, &buffer, buffer.len, 0, null, null);
            const received: usize = switch (linux.errno(rc)) {
                .SUCCESS => @intCast(rc),
                else => |err| if (isFatalSocketError(err)) return logStop(err) else continue,
            };
            self.handlePacket(buffer[0..received]);
        }
    }

    fn logStop(err: linux.E) void {
        std.log.err("Lite3 receive thread stopped: {s}", .{@tagName(err)});
    }
};

pub const Timer = struct {
    interval_ns: u64,
    next_ns: u64,

    pub fn init(interval_ms: u32) Error!Timer {
        if (interval_ms == 0) return error.InvalidInterval;
        return .{
            .interval_ns = @as(u64, interval_ms) * std.time.ns_per_ms,
            .next_ns = try monotonicNs(),
        };
    }

    /// Blocks until the next tick. Missed intervals (for example during the
    /// seven-second `robotStateInit()` call) are drained in one step, matching
    /// Linux `timerfd` so the loop never bursts catch-up ticks.
    pub fn wait(self: *Timer) void {
        const now = monotonicNs() catch return;
        const next = self.next_ns + self.interval_ns;
        if (now >= next) {
            const missed = (now - self.next_ns) / self.interval_ns;
            self.next_ns += missed * self.interval_ns;
            return;
        }
        self.next_ns = next;

        const target = linux.timespec{
            .sec = @intCast(self.next_ns / std.time.ns_per_s),
            .nsec = @intCast(self.next_ns % std.time.ns_per_s),
        };
        while (true) {
            const rc = linux.clock_nanosleep(.MONOTONIC, .{ .ABSTIME = true }, &target, null);
            if (linux.errno(rc) == .INTR) continue;
            return;
        }
    }

    pub fn currentTime(self: *const Timer) f64 {
        // Vendor compat: method shape of `DRTimer::GetCurrentTime`; no timer state is used.
        _ = self;
        return seconds(monotonicNs() catch unreachable);
    }

    pub fn intervalTime(self: *const Timer, start_time: f64) f64 {
        return self.currentTime() - start_time;
    }
};
