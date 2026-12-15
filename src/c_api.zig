//! C ABI for the pure-Zig Lite3 Motion SDK.
//!
//! These exports mirror the old hand-written wrapper (`Sender_create`,
//! `Receiver_startWork`, `UDPSocket_SendTo`, ...) but are implemented entirely
//! in Zig. Build `liblite3_motion_sdk.a` and include `include/lite3_motion_sdk.h`.
//!
//! The library links libc (`-lc`/`-lpthread` when linked by a C compiler)
//! because `std.Thread` uses pthreads in this configuration.

const std = @import("std");
const linux = std.os.linux;
const sdk = @import("sdk.zig");
const protocol = @import("protocol.zig");
const motion = @import("motion.zig");

pub const ReceiverCallback = *const fn (code: c_int, user_data: ?*anyopaque) callconv(.c) void;
pub const SocketOnError = *const fn (error_code: c_int, message: [*:0]const u8) callconv(.c) void;
pub const SocketOnMessage = *const fn (
    message: [*:0]const u8,
    host: [*:0]const u8,
    port: u16,
    user_data: ?*anyopaque,
) callconv(.c) void;
pub const SocketOnRaw = *const fn (
    buffer: [*]const u8,
    length: c_int,
    host: [*:0]const u8,
    port: u16,
    user_data: ?*anyopaque,
) callconv(.c) void;

const einval: c_int = @intCast(@backingInt(linux.E.INVAL));

fn alloc(comptime T: type) ?*T {
    const raw = std.c.malloc(@sizeOf(T)) orelse return null;
    const pointer: *T = @ptrCast(@alignCast(raw));
    pointer.* = std.mem.zeroes(T);
    return pointer;
}

fn release(pointer: anytype) void {
    std.c.free(@ptrCast(pointer));
}

fn report(on_error: ?SocketOnError, code: c_int, message: [*:0]const u8) void {
    if (on_error) |callback| callback(code, message);
}

fn errnoCode(rc: anytype) c_int {
    return @intCast(@backingInt(linux.errno(rc)));
}

fn resolveAddressZ(host: [*:0]const u8, port: u16) ?linux.sockaddr.in {
    if (sdk.parseIp4(std.mem.span(host))) |address| {
        var copy = address;
        copy.port = std.mem.nativeToBig(u16, port);
        return copy;
    } else |_| {}

    var hints: std.c.addrinfo = std.mem.zeroes(std.c.addrinfo);
    hints.family = @intCast(linux.AF.INET);
    hints.socktype = @intCast(linux.SOCK.DGRAM);

    var result: ?*std.c.addrinfo = null;
    if (@backingInt(std.c.getaddrinfo(host, null, &hints, &result)) != 0) return null;
    defer {
        if (result) |first| std.c.freeaddrinfo(first);
    }

    var current = result;
    while (current) |info| : (current = info.next) {
        if (info.family != @as(i32, @intCast(linux.AF.INET))) continue;
        const raw = info.addr orelse continue;
        const address: *const linux.sockaddr.in = @ptrCast(@alignCast(raw));
        var copy = address.*;
        copy.port = std.mem.nativeToBig(u16, port);
        return copy;
    }
    return null;
}

fn formatIp4(address: u32, out: *[16]u8) [*:0]const u8 {
    const octets: [4]u8 = @bitCast(address);
    const text = std.fmt.bufPrint(out[0..15], "{d}.{d}.{d}.{d}", .{
        octets[0], octets[1], octets[2], octets[3],
    }) catch {
        out[0] = 0;
        return @ptrCast(out);
    };
    out[text.len] = 0;
    return @ptrCast(out);
}

// ---------------------------------------------------------------------------
// Sender
// ---------------------------------------------------------------------------

const CSender = struct {
    sender: sdk.Sender,
};

export fn Sender_create() ?*anyopaque {
    const handle = alloc(CSender) orelse return null;
    handle.sender = sdk.Sender.initDefault() catch {
        release(handle);
        return null;
    };
    return handle;
}

export fn Sender_createWithIpPort(ip: ?[*:0]const u8, port: u16) ?*anyopaque {
    const host = if (ip) |text| text else protocol.default_ip;
    const destination = resolveAddressZ(host, port) orelse return null;
    const handle = alloc(CSender) orelse return null;
    handle.sender = sdk.Sender.initWithAddress(destination) catch {
        release(handle);
        return null;
    };
    return handle;
}

export fn Sender_destroy(handle: ?*anyopaque) void {
    const raw = handle orelse return;
    const sender: *CSender = @ptrCast(@alignCast(raw));
    sender.sender.deinit();
    release(sender);
}

export fn Sender_sendCmd(handle: ?*anyopaque, command: ?*const protocol.RobotCmd) void {
    const raw = handle orelse return;
    const command_value = command orelse return;
    const sender: *CSender = @ptrCast(@alignCast(raw));
    sender.sender.sendCmd(command_value);
}

export fn Sender_controlGet(handle: ?*anyopaque, mode: u32) void {
    const raw = handle orelse return;
    const sender: *CSender = @ptrCast(@alignCast(raw));
    switch (mode) {
        1 => sender.sender.controlGet(.robot),
        2 => sender.sender.controlGet(.sdk),
        // Vendor compat: `mode` stays a raw uint32 (`SDK`/`ROBOT` macros); other values are ignored.
        else => {},
    }
}

export fn Sender_allJointBackZero(handle: ?*anyopaque) void {
    const raw = handle orelse return;
    const sender: *CSender = @ptrCast(@alignCast(raw));
    sender.sender.allJointBackZero();
}

export fn Sender_robotStateInit(handle: ?*anyopaque) void {
    const raw = handle orelse return;
    const sender: *CSender = @ptrCast(@alignCast(raw));
    sender.sender.robotStateInit();
}

export fn Sender_setCmd(handle: ?*anyopaque, code: u32, value: u32) void {
    const raw = handle orelse return;
    const sender: *CSender = @ptrCast(@alignCast(raw));
    sender.sender.setCmd(code, value);
}

/// Turns `Sender_sendCmd` joint-limit clipping on (default) or off.
export fn Sender_setJointLimitClip(handle: ?*anyopaque, enabled: bool) void {
    const raw = handle orelse return;
    const sender: *CSender = @ptrCast(@alignCast(raw));
    sender.sender.clip_joint_limits = enabled;
}

// ---------------------------------------------------------------------------
// Receiver
// ---------------------------------------------------------------------------

const CReceiver = struct {
    receiver: sdk.Receiver,
    /// Vendor compat: updated live on the receive thread for every 0x0906
    /// packet so a pointer taken once from `Receiver_getState()` keeps seeing
    /// fresh data, as with the vendor `Receiver::GetState()` reference. Reads
    /// through it can tear; `Receiver_copyState()` cannot.
    state: protocol.RobotData = std.mem.zeroes(protocol.RobotData),
    /// Guarded by `receiver.callback_gate`, like the Zig-level callback.
    callback: ?ReceiverCallback = null,
    user_data: ?*anyopaque = null,
};

/// Runs on the receive thread with `receiver.callback_gate` held.
fn receiverTrampoline(code: u32, user_data: ?*anyopaque) void {
    const raw = user_data orelse return;
    const receiver: *CReceiver = @ptrCast(@alignCast(raw));
    receiver.state = receiver.receiver.getState();
    if (receiver.callback) |cb| cb(@intCast(code), receiver.user_data);
}

export fn Receiver_create() ?*anyopaque {
    const handle = alloc(CReceiver) orelse return null;
    handle.receiver = sdk.Receiver.init() catch {
        release(handle);
        return null;
    };
    handle.receiver.registerCallback(receiverTrampoline, handle);
    handle.receiver.start() catch {
        handle.receiver.deinit();
        release(handle);
        return null;
    };
    return handle;
}

export fn Receiver_destroy(handle: ?*anyopaque) void {
    const raw = handle orelse return;
    const receiver: *CReceiver = @ptrCast(@alignCast(raw));
    receiver.receiver.deinit();
    release(receiver);
}

/// Vendor compat: `Receiver_create` already starts the thread, so this is a no-op.
export fn Receiver_startWork(handle: ?*anyopaque) void {
    const raw = handle orelse return;
    const receiver: *CReceiver = @ptrCast(@alignCast(raw));
    receiver.receiver.start() catch {};
}

export fn Receiver_registerCallback(
    handle: ?*anyopaque,
    callback: ?ReceiverCallback,
    user_data: ?*anyopaque,
) void {
    const raw = handle orelse return;
    const receiver: *CReceiver = @ptrCast(@alignCast(raw));
    const gate = &receiver.receiver.callback_gate;
    const taken = gate.lockUpdate();
    defer gate.unlockUpdate(taken);
    receiver.callback = callback;
    receiver.user_data = user_data;
}

export fn Receiver_getState(handle: ?*anyopaque) ?*protocol.RobotData {
    const raw = handle orelse return null;
    const receiver: *CReceiver = @ptrCast(@alignCast(raw));
    return &receiver.state;
}

/// Copies a consistent snapshot of the newest robot state into `out`.
export fn Receiver_copyState(handle: ?*anyopaque, out: ?*protocol.RobotData) void {
    const raw = handle orelse return;
    const destination = out orelse return;
    const receiver: *CReceiver = @ptrCast(@alignCast(raw));
    destination.* = receiver.receiver.getState();
}

// ---------------------------------------------------------------------------
// DRTimer
// ---------------------------------------------------------------------------

const CTimer = struct {
    timer: ?sdk.Timer = null,
};

export fn DRTimer_create() ?*anyopaque {
    return alloc(CTimer);
}

export fn DRTimer_destroy(handle: ?*anyopaque) void {
    const raw = handle orelse return;
    const timer: *CTimer = @ptrCast(@alignCast(raw));
    release(timer);
}

export fn DRTimer_init(handle: ?*anyopaque, interval_ms: c_int) void {
    const raw = handle orelse return;
    const timer: *CTimer = @ptrCast(@alignCast(raw));
    if (interval_ms <= 0) {
        std.log.err("DRTimer_init: invalid interval {d} ms", .{interval_ms});
        return;
    }
    timer.timer = sdk.Timer.init(@intCast(interval_ms)) catch null;
}

/// Vendor compat: `TimerInterrupt` convention — `false` after a tick, `true`
/// means "no tick" (here: timer not initialized); callers `continue` on `true`.
export fn DRTimer_interrupt(handle: ?*anyopaque) bool {
    const raw = handle orelse return true;
    const timer: *CTimer = @ptrCast(@alignCast(raw));
    if (timer.timer) |*value| {
        value.wait();
        return false;
    }
    return true;
}

export fn DRTimer_getCurrentTime(handle: ?*anyopaque) f64 {
    const raw = handle orelse return 0.0;
    const timer: *CTimer = @ptrCast(@alignCast(raw));
    if (timer.timer) |value| return value.currentTime();
    return sdk.currentSeconds();
}

export fn DRTimer_getIntervalTime(handle: ?*anyopaque, start_time: f64) f64 {
    if (handle == null) return 0.0;
    return DRTimer_getCurrentTime(handle) - start_time;
}

// ---------------------------------------------------------------------------
// Command
// ---------------------------------------------------------------------------
// Vendor compat: plain data holders from the old wrapper; nothing in the SDK
// uses them.

const CCommand = struct {
    code: u32,
    value: i32,
    parameters: ?*anyopaque,
    parameters_size: usize,
};

export fn Command_CreateWithValue(command_code: u32, command_value: i32) ?*anyopaque {
    const command = alloc(CCommand) orelse return null;
    command.code = command_code;
    command.value = command_value;
    return command;
}

export fn Command_CreateWithParameters(
    command_code: u32,
    parameters_size: usize,
    parameters: ?*anyopaque,
) ?*anyopaque {
    const command = alloc(CCommand) orelse return null;
    command.code = command_code;
    command.parameters = parameters;
    command.parameters_size = parameters_size;
    return command;
}

export fn Command_Destroy(handle: ?*anyopaque) void {
    const raw = handle orelse return;
    const command: *CCommand = @ptrCast(@alignCast(raw));
    release(command);
}

export fn Command_GetCode(handle: ?*anyopaque) u32 {
    const raw = handle orelse return 0;
    const command: *CCommand = @ptrCast(@alignCast(raw));
    return command.code;
}

export fn Command_GetValue(handle: ?*anyopaque) i32 {
    const raw = handle orelse return 0;
    const command: *CCommand = @ptrCast(@alignCast(raw));
    return command.value;
}

export fn Command_GetParametersSize(handle: ?*anyopaque) usize {
    const raw = handle orelse return 0;
    const command: *CCommand = @ptrCast(@alignCast(raw));
    return command.parameters_size;
}

export fn Command_GetParameters(handle: ?*anyopaque) ?*anyopaque {
    const raw = handle orelse return null;
    const command: *CCommand = @ptrCast(@alignCast(raw));
    return command.parameters;
}

// ---------------------------------------------------------------------------
// UDPSocket
// ---------------------------------------------------------------------------
// Vendor compat: generic socket API from the old wrapper; the SDK itself does
// not use it.

const CUDPSocket = struct {
    fd: linux.fd_t,
    /// Only sockets created by `UDPSocket_Create(-1, ...)` are closed on destroy.
    owns_fd: bool,
    /// Guards the callbacks below against their execution.
    gate: sdk.CallbackGate = .{},
    on_message: ?SocketOnMessage = null,
    on_raw: ?SocketOnRaw = null,
    message_user_data: ?*anyopaque = null,
    raw_user_data: ?*anyopaque = null,
    running: std.atomic.Value(bool) = std.atomic.Value(bool).init(false),
    thread: ?std.Thread = null,
    /// Heap-resident receive buffer to keep the receive thread stack small.
    recv_buf: [65536]u8 = undefined,
};

fn logUdpReceiveStop(err: linux.E) void {
    std.log.err("UDPSocket receive thread stopped: {s}", .{@tagName(err)});
}

fn udpReceiveLoop(socket: *CUDPSocket) void {
    while (socket.running.load(.acquire)) {
        var poll_fds = [_]linux.pollfd{.{
            .fd = socket.fd,
            .events = linux.POLL.IN,
            .revents = 0,
        }};
        const poll_rc = linux.poll(&poll_fds, 1, 100);
        switch (linux.errno(poll_rc)) {
            .SUCCESS => {},
            else => |err| if (sdk.isFatalSocketError(err)) return logUdpReceiveStop(err) else continue,
        }
        if (poll_rc == 0) continue;
        if (poll_fds[0].revents & linux.POLL.NVAL != 0) return logUdpReceiveStop(.BADF);
        if (poll_fds[0].revents & linux.POLL.IN == 0) {
            if (poll_fds[0].revents & (linux.POLL.ERR | linux.POLL.HUP) != 0) {
                _ = sdk.clearSocketError(socket.fd);
            }
            continue;
        }

        var source: linux.sockaddr.in = undefined;
        var source_length: linux.socklen_t = @sizeOf(linux.sockaddr.in);
        const rc = linux.recvfrom(
            socket.fd,
            &socket.recv_buf,
            socket.recv_buf.len,
            0,
            @ptrCast(&source),
            &source_length,
        );
        const received: usize = switch (linux.errno(rc)) {
            .SUCCESS => @intCast(rc),
            else => |err| if (sdk.isFatalSocketError(err)) return logUdpReceiveStop(err) else continue,
        };

        socket.recv_buf[@min(received, socket.recv_buf.len - 1)] = 0;
        var host: [16]u8 = undefined;
        const host_ptr = formatIp4(source.addr, &host);
        const port = std.mem.bigToNative(u16, source.port);

        socket.gate.enter();
        defer socket.gate.leave();
        if (socket.on_message) |callback| {
            callback(@ptrCast(&socket.recv_buf), host_ptr, port, socket.message_user_data);
        }
        if (socket.on_raw) |callback| {
            callback(&socket.recv_buf, @intCast(received), host_ptr, port, socket.raw_user_data);
        }
    }
}

/// `socket_id >= 0` borrows an existing fd: it is never closed here.
/// Vendor compat: `use_connect` is accepted but ignored; the receive loop
/// always reports the real sender address, connected or not.
export fn UDPSocket_Create(
    socket_id: c_int,
    on_error: ?SocketOnError,
    use_connect: c_int,
) ?*anyopaque {
    _ = use_connect;
    const owns_fd = socket_id < 0;
    const fd: linux.fd_t = if (!owns_fd)
        @intCast(socket_id)
    else blk: {
        const rc = linux.socket(linux.AF.INET, linux.SOCK.DGRAM, 0);
        if (linux.errno(rc) != .SUCCESS) {
            report(on_error, errnoCode(rc), "Socket creating error.");
            return null;
        }
        break :blk @intCast(rc);
    };

    const handle = alloc(CUDPSocket) orelse {
        if (owns_fd) _ = linux.close(fd);
        return null;
    };
    handle.fd = fd;
    handle.owns_fd = owns_fd;
    handle.running.store(true, .release);
    handle.thread = std.Thread.spawn(.{}, udpReceiveLoop, .{handle}) catch {
        handle.running.store(false, .release);
        if (owns_fd) _ = linux.close(fd);
        release(handle);
        return null;
    };
    return handle;
}

export fn UDPSocket_Destroy(handle: ?*anyopaque) void {
    const raw = handle orelse return;
    const socket: *CUDPSocket = @ptrCast(@alignCast(raw));
    socket.running.store(false, .release);
    if (socket.thread) |thread| thread.join();
    if (socket.owns_fd) _ = linux.close(socket.fd);
    release(socket);
}

export fn UDPSocket_SendTo(
    handle: ?*anyopaque,
    bytes: ?[*]const u8,
    bytes_length: usize,
    host: ?[*:0]const u8,
    port: u16,
    on_error: ?SocketOnError,
) void {
    const raw = handle orelse return;
    const data = bytes orelse return;
    const host_text = host orelse {
        report(on_error, einval, "Invalid address.");
        return;
    };
    const socket: *CUDPSocket = @ptrCast(@alignCast(raw));

    const address = resolveAddressZ(host_text, port) orelse {
        report(on_error, einval, "Invalid address.");
        return;
    };
    const rc = linux.sendto(
        socket.fd,
        data,
        bytes_length,
        0,
        @ptrCast(&address),
        @sizeOf(linux.sockaddr.in),
    );
    if (linux.errno(rc) != .SUCCESS) {
        report(on_error, errnoCode(rc), "Cannot send message to the address.");
    }
}

export fn UDPSocket_SendToString(
    handle: ?*anyopaque,
    message: ?[*:0]const u8,
    host: ?[*:0]const u8,
    port: u16,
    on_error: ?SocketOnError,
) void {
    const text = message orelse return;
    const bytes = std.mem.span(text);
    UDPSocket_SendTo(handle, bytes.ptr, bytes.len, host, port, on_error);
}

export fn UDPSocket_Connect(
    handle: ?*anyopaque,
    host: ?[*:0]const u8,
    port: u16,
    on_error: ?SocketOnError,
) void {
    const raw = handle orelse return;
    const host_text = host orelse {
        report(on_error, einval, "Invalid address.");
        return;
    };
    const socket: *CUDPSocket = @ptrCast(@alignCast(raw));
    const address = resolveAddressZ(host_text, port) orelse {
        report(on_error, einval, "Invalid address.");
        return;
    };
    const rc = linux.connect(socket.fd, @ptrCast(&address), @sizeOf(linux.sockaddr.in));
    if (linux.errno(rc) != .SUCCESS) {
        report(on_error, errnoCode(rc), "Connection failed to the host.");
    }
}

export fn UDPSocket_ConnectIP(
    handle: ?*anyopaque,
    ipv4: u32,
    port: u16,
    on_error: ?SocketOnError,
) void {
    const raw = handle orelse return;
    const socket: *CUDPSocket = @ptrCast(@alignCast(raw));
    var address = linux.sockaddr.in{
        .family = @intCast(linux.AF.INET),
        .port = std.mem.nativeToBig(u16, port),
        .addr = ipv4,
    };
    const rc = linux.connect(socket.fd, @ptrCast(&address), @sizeOf(linux.sockaddr.in));
    if (linux.errno(rc) != .SUCCESS) {
        report(on_error, errnoCode(rc), "Connection failed to the host.");
    }
}

fn socketSend(socket: *CUDPSocket, bytes: [*]const u8, bytes_length: usize) c_int {
    const rc = linux.sendto(socket.fd, bytes, bytes_length, 0, null, 0);
    if (linux.errno(rc) != .SUCCESS) return -1;
    return @intCast(rc);
}

export fn UDPSocket_Send(
    handle: ?*anyopaque,
    bytes: ?[*]const u8,
    bytes_length: usize,
) c_int {
    const raw = handle orelse return -1;
    const data = bytes orelse return -1;
    const socket: *CUDPSocket = @ptrCast(@alignCast(raw));
    return socketSend(socket, data, bytes_length);
}

export fn UDPSocket_SendString(handle: ?*anyopaque, message: ?[*:0]const u8) c_int {
    const raw = handle orelse return -1;
    const text = message orelse return -1;
    const socket: *CUDPSocket = @ptrCast(@alignCast(raw));
    const bytes = std.mem.span(text);
    return socketSend(socket, bytes.ptr, bytes.len);
}

export fn UDPSocket_SetOnMessageReceived(
    handle: ?*anyopaque,
    callback: ?SocketOnMessage,
    user_data: ?*anyopaque,
) void {
    const raw = handle orelse return;
    const socket: *CUDPSocket = @ptrCast(@alignCast(raw));
    const taken = socket.gate.lockUpdate();
    defer socket.gate.unlockUpdate(taken);
    socket.on_message = callback;
    socket.message_user_data = user_data;
}

export fn UDPSocket_SetOnRawMessageReceived(
    handle: ?*anyopaque,
    callback: ?SocketOnRaw,
    user_data: ?*anyopaque,
) void {
    const raw = handle orelse return;
    const socket: *CUDPSocket = @ptrCast(@alignCast(raw));
    const taken = socket.gate.lockUpdate();
    defer socket.gate.unlockUpdate(taken);
    socket.on_raw = callback;
    socket.raw_user_data = user_data;
}

// ---------------------------------------------------------------------------
// UDPServer
// ---------------------------------------------------------------------------
// Vendor compat: kept from the old wrapper (bind / broadcast only, no receive
// path); the SDK itself does not use it.

const CUDPServer = struct {
    fd: linux.fd_t,
};

export fn UDPServer_create() ?*anyopaque {
    const fd = sdk.openUdpSocket() catch return null;
    const handle = alloc(CUDPServer) orelse {
        _ = linux.close(fd);
        return null;
    };
    handle.fd = fd;
    return handle;
}

export fn UDPServer_destroy(handle: ?*anyopaque) void {
    const raw = handle orelse return;
    const server: *CUDPServer = @ptrCast(@alignCast(raw));
    _ = linux.close(server.fd);
    release(server);
}

fn udpServerBindImpl(
    server: *CUDPServer,
    ip_text: [*:0]const u8,
    port: u16,
    on_error: ?SocketOnError,
) void {
    const address = resolveAddressZ(ip_text, port) orelse {
        report(on_error, einval, "Invalid address. Address type not supported.");
        return;
    };
    const rc = linux.bind(server.fd, @ptrCast(&address), @sizeOf(linux.sockaddr.in));
    if (linux.errno(rc) != .SUCCESS) {
        report(on_error, errnoCode(rc), "Cannot bind the socket.");
    }
}

export fn UDPServer_bind(
    handle: ?*anyopaque,
    ipv4: ?[*:0]const u8,
    port: u16,
    on_error: ?SocketOnError,
) void {
    const raw = handle orelse {
        report(on_error, einval, "Invalid server or IP address.");
        return;
    };
    const ip_text = ipv4 orelse {
        report(on_error, einval, "Invalid server or IP address.");
        return;
    };
    const server: *CUDPServer = @ptrCast(@alignCast(raw));
    udpServerBindImpl(server, ip_text, port, on_error);
}

export fn UDPServer_bind_port(handle: ?*anyopaque, port: c_int, on_error: ?SocketOnError) void {
    const raw = handle orelse {
        report(on_error, einval, "Invalid server or port number.");
        return;
    };
    if (port < 0 or port > 65535) {
        report(on_error, einval, "Invalid server or port number.");
        return;
    }
    const server: *CUDPServer = @ptrCast(@alignCast(raw));
    udpServerBindImpl(server, "0.0.0.0", @intCast(port), on_error);
}

export fn UDPServer_set_broadcast(handle: ?*anyopaque, on_error: ?SocketOnError) void {
    const raw = handle orelse {
        report(on_error, einval, "Invalid server.");
        return;
    };
    const server: *CUDPServer = @ptrCast(@alignCast(raw));
    var enabled: c_int = 1;
    const rc = linux.setsockopt(
        server.fd,
        linux.SOL.SOCKET,
        linux.SO.BROADCAST,
        @ptrCast(&enabled),
        @sizeOf(c_int),
    );
    if (linux.errno(rc) != .SUCCESS) {
        report(on_error, errnoCode(rc), "setsockopt(SO_BROADCAST) failed.");
    }
}

// ---------------------------------------------------------------------------
// Motion helpers
// ---------------------------------------------------------------------------

export fn preStandUp(
    command: ?*protocol.RobotCmd,
    time: f64,
    data_state: ?*const protocol.RobotData,
) void {
    const cmd = command orelse return;
    const state = data_state orelse return;
    motion.preStandUp(cmd, time, state);
}

export fn standUp(
    command: ?*protocol.RobotCmd,
    time: f64,
    data_state: ?*const protocol.RobotData,
) void {
    const cmd = command orelse return;
    const state = data_state orelse return;
    motion.standUp(cmd, time, state);
}

export fn getInitData(data: protocol.LegData, time: f64) void {
    motion.getInitData(data, time);
}

export fn cubicSpline(
    init_position: f64,
    init_velocity: f64,
    goal_position: f64,
    goal_velocity: f64,
    run_time: f64,
    cycle_time: f64,
    total_time: f64,
    sub_goal_position: ?*f64,
    sub_goal_position_next: ?*f64,
    sub_goal_position_next2: ?*f64,
) void {
    const p0 = sub_goal_position orelse return;
    const p1 = sub_goal_position_next orelse return;
    const p2 = sub_goal_position_next2 orelse return;
    motion.cubicSpline(
        init_position,
        init_velocity,
        goal_position,
        goal_velocity,
        run_time,
        cycle_time,
        total_time,
        p0,
        p1,
        p2,
    );
}

export fn swingToAngle(
    initial_angle: ?*const [3]f64,
    final_angle: ?*const [3]f64,
    total_time: f64,
    run_time: f64,
    cycle_time: f64,
    leg: c_int,
    command: ?*protocol.RobotCmd,
    data_state: ?*const protocol.RobotData,
) void {
    _ = data_state; // Vendor compat: parameter kept from the vendor signature, unused.
    const init_a = initial_angle orelse return;
    const final_a = final_angle orelse return;
    const cmd = command orelse return;
    if (leg < 0 or leg > 3) return;
    motion.swingToAngle(
        init_a.*,
        final_a.*,
        total_time,
        run_time,
        cycle_time,
        @intCast(leg),
        cmd,
    );
}
