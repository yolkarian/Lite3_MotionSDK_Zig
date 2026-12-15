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

pub fn parseIp4(text: []const u8) Error!linux.sockaddr.in {
    var octets: [4]u8 = undefined;
    var parts = std.mem.splitScalar(u8, text, '.');

    var index: usize = 0;
    while (parts.next()) |part| : (index += 1) {
        if (index == octets.len) return error.InvalidAddress;
        octets[index] = std.fmt.parseInt(u8, part, 10) catch return error.InvalidAddress;
    }
    if (index != octets.len) return error.InvalidAddress;

    return .{
        .family = @intCast(linux.AF.INET),
        // `s_addr` is stored in network byte order; a bitcast of the octets
        // gives exactly that memory layout on little-endian targets.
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

fn spinLock(flag: *std.atomic.Value(u32)) void {
    while (flag.cmpxchgWeak(0, 1, .acquire, .monotonic) != null) {
        std.atomic.spinLoopHint();
    }
}

fn spinUnlock(flag: *std.atomic.Value(u32)) void {
    flag.store(0, .release);
}

pub const Sender = struct {
    fd: linux.fd_t,
    destination: linux.sockaddr.in,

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
        if (err != .SUCCESS) std.log.err("Lite3 sendto failed: {s}", .{@tagName(err)});
    }

    fn sendParameters(self: *Sender, code: u32, payload: []const u8) void {
        self.sendFrame(code, @intCast(payload.len), .multi_value, payload);
    }

    fn sendValue(self: *Sender, code: u32, value: u32) void {
        self.sendFrame(code, value, .single_value, &.{});
    }

    pub fn sendCmd(self: *Sender, cmd: *const protocol.RobotCmd) void {
        self.sendParameters(protocol.cmd_send_cmd, std.mem.asBytes(cmd));
    }

    pub fn controlGet(self: *Sender, mode: protocol.ControlMode) void {
        switch (mode) {
            .robot => {
                // Match the vendor library: enter damping protection
                // (kd = 5.0 on all 12 joints) for two seconds before
                // releasing control back to the onboard controller.
                var damping_command = std.mem.zeroes(protocol.RobotCmd);
                for (&damping_command.joint_cmd) |*joint| {
                    joint.kd = 5.0;
                }
                self.sendCmd(&damping_command);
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
        self.sendValue(protocol.cmd_acquire_control, 0);
    }

    pub fn setCmd(self: *Sender, code: u32, value: u32) void {
        self.sendValue(code, value);
    }
};

pub const Receiver = struct {
    fd: linux.fd_t,
    thread: ?std.Thread = null,
    running: std.atomic.Value(bool) = std.atomic.Value(bool).init(false),
    /// Protects `state` between the receive thread and the control loop.
    lock_state: std.atomic.Value(u32) = std.atomic.Value(u32).init(0),
    /// Protects `callback` and `user_data` so registration is thread-safe.
    lock_cb: std.atomic.Value(u32) = std.atomic.Value(u32).init(0),
    state: protocol.RobotData = std.mem.zeroes(protocol.RobotData),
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

    pub fn registerCallback(
        self: *Receiver,
        callback: ?MessageCallback,
        user_data: ?*anyopaque,
    ) void {
        spinLock(&self.lock_cb);
        defer spinUnlock(&self.lock_cb);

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

    /// Returns a torn-read-free copy of the newest robot state.
    pub fn getState(self: *Receiver) protocol.RobotData {
        spinLock(&self.lock_state);
        defer spinUnlock(&self.lock_state);

        var snapshot: protocol.RobotData = undefined;
        @memcpy(std.mem.asBytes(&snapshot), std.mem.asBytes(&self.state));
        return snapshot;
    }

    fn publish(self: *Receiver, state: protocol.RobotData) void {
        spinLock(&self.lock_state);
        defer spinUnlock(&self.lock_state);

        self.state = state;
    }

    fn handlePacket(self: *Receiver, packet: []const u8) void {
        const frame = protocol.decodeFrame(packet) orelse return;
        if (frame.code != protocol.cmd_state_update) return;
        const state = protocol.decodeRobotData(frame) orelse return;

        self.publish(state);

        spinLock(&self.lock_cb);
        const callback = self.callback;
        const user_data = self.user_data;
        spinUnlock(&self.lock_cb);

        if (callback) |cb| cb(frame.code, user_data);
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
                .INTR => continue,
                else => return,
            }
            if (poll_rc == 0) continue;
            if (poll_fds[0].revents & linux.POLL.NVAL != 0) return;
            if (poll_fds[0].revents & linux.POLL.IN == 0) {
                if (poll_fds[0].revents & (linux.POLL.ERR | linux.POLL.HUP) != 0) {
                    _ = clearSocketError(self.fd);
                }
                continue;
            }

            var source: linux.sockaddr = undefined;
            var source_length: linux.socklen_t = @sizeOf(linux.sockaddr);
            const rc = linux.recvfrom(
                self.fd,
                &buffer,
                buffer.len,
                0,
                &source,
                &source_length,
            );
            const received: usize = switch (linux.errno(rc)) {
                .SUCCESS => @intCast(rc),
                .INTR, .AGAIN, .CONNREFUSED => continue,
                else => return,
            };
            self.handlePacket(buffer[0..received]);
        }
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
        _ = self;
        return seconds(monotonicNs() catch unreachable);
    }

    pub fn intervalTime(self: *const Timer, start_time: f64) f64 {
        return self.currentTime() - start_time;
    }
};
