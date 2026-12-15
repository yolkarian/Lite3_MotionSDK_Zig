//! Linux loopback test for the transport layer. No robot required.
//!
//!   zig build loopback -Dtarget=x86_64-linux-gnu
//!   zig-out/bin/lite3_loopback_test

const std = @import("std");
const linux = std.os.linux;
const sdk = @import("lite3_motion_sdk");
const protocol = sdk.protocol;

var updates = std.atomic.Value(usize).init(0);

fn onUpdate(code: u32, user_data: ?*anyopaque) void {
    if (code != protocol.cmd_state_update) return;
    const counter: *std.atomic.Value(usize) = @ptrCast(@alignCast(user_data.?));
    _ = counter.fetchAdd(1, .monotonic);
}

var slow_started = std.atomic.Value(bool).init(false);
var slow_finished = std.atomic.Value(bool).init(false);

fn onSlowUpdate(_: u32, _: ?*anyopaque) void {
    slow_started.store(true, .release);
    sleepMs(200);
    slow_finished.store(true, .release);
}

var self_unregister_calls = std.atomic.Value(usize).init(0);

fn onSelfUnregister(_: u32, user_data: ?*anyopaque) void {
    _ = self_unregister_calls.fetchAdd(1, .monotonic);
    const receiver: *sdk.Receiver = @ptrCast(@alignCast(user_data.?));
    receiver.registerCallback(null, null);
}

fn check(condition: bool, comptime message: []const u8) !void {
    if (!condition) {
        std.debug.print("FAIL: {s}\n", .{message});
        return error.TestFailed;
    }
}

fn loopbackAddress(port: u16) linux.sockaddr.in {
    return .{
        .family = @intCast(linux.AF.INET),
        .port = std.mem.nativeToBig(u16, port),
        .addr = @bitCast([4]u8{ 127, 0, 0, 1 }),
    };
}

fn bindLoopback() !struct { fd: linux.fd_t, port: u16 } {
    const rc = linux.socket(linux.AF.INET, linux.SOCK.DGRAM, 0);
    if (linux.errno(rc) != .SUCCESS) return error.Socket;
    const fd: linux.fd_t = @intCast(rc);
    errdefer _ = linux.close(fd);

    var address = loopbackAddress(0);
    const bind_rc = linux.bind(fd, @ptrCast(&address), @sizeOf(linux.sockaddr.in));
    if (linux.errno(bind_rc) != .SUCCESS) return error.Bind;

    var bound: linux.sockaddr.in = undefined;
    var bound_len: linux.socklen_t = @sizeOf(linux.sockaddr.in);
    const name_rc = linux.getsockname(fd, @ptrCast(&bound), &bound_len);
    if (linux.errno(name_rc) != .SUCCESS) return error.Getsockname;

    return .{ .fd = fd, .port = std.mem.bigToNative(u16, bound.port) };
}

fn sendTo(fd: linux.fd_t, address: linux.sockaddr.in, bytes: []const u8) !void {
    const rc = linux.sendto(
        fd,
        bytes.ptr,
        bytes.len,
        0,
        @ptrCast(&address),
        @sizeOf(linux.sockaddr.in),
    );
    if (linux.errno(rc) != .SUCCESS) return error.Send;
    if (rc != bytes.len) return error.ShortSend;
}

fn receive(fd: linux.fd_t, buffer: []u8, timeout_ms: i32) ![]u8 {
    var poll_fds = [_]linux.pollfd{.{
        .fd = fd,
        .events = linux.POLL.IN,
        .revents = 0,
    }};
    const poll_rc = linux.poll(&poll_fds, 1, timeout_ms);
    if (linux.errno(poll_rc) != .SUCCESS or poll_rc == 0) return error.Timeout;

    var source: linux.sockaddr = undefined;
    var source_len: linux.socklen_t = @sizeOf(linux.sockaddr);
    const rc = linux.recvfrom(fd, buffer.ptr, buffer.len, 0, &source, &source_len);
    if (linux.errno(rc) != .SUCCESS) return error.Receive;
    return buffer[0..@intCast(rc)];
}

fn sleepMs(ms: u64) void {
    var request = linux.timespec{
        .sec = @intCast(ms / 1000),
        .nsec = @intCast((ms % 1000) * std.time.ns_per_ms),
    };
    _ = linux.nanosleep(&request, null);
}

fn testSender() !void {
    const listener = try bindLoopback();
    defer _ = linux.close(listener.fd);

    var sender = try sdk.Sender.init("127.0.0.1", listener.port);
    defer sender.deinit();

    var command = std.mem.zeroes(protocol.RobotCmd);
    command.joint_cmd[0].position = 1.5; // HipX above upper limit, kp != 0
    command.joint_cmd[0].kp = 30;
    command.joint_cmd[1].position = -1.0; // HipY inside limits, kp != 0
    command.joint_cmd[1].kp = 30;
    command.joint_cmd[2].kp = 30; // Knee at 0.0 below lower limit, kp != 0
    command.joint_cmd[5].kd = 2.5; // Knee at 0.0 with kp == 0 (damping) -> stays 0.0
    command.joint_cmd[11].kp = 42;

    var buffer: [protocol.header_size + protocol.max_payload]u8 = undefined;

    sender.sendCmd(&command);
    const packet = try receive(listener.fd, &buffer, 1000);
    const frame = protocol.decodeFrame(packet) orelse return error.TestFailed;
    try check(frame.code == protocol.cmd_send_cmd, "sendCmd code");
    try check(frame.kind == .multi_value, "sendCmd kind");
    try check(frame.arg == @sizeOf(protocol.RobotCmd), "sendCmd size");
    try check(frame.payload.len == @sizeOf(protocol.RobotCmd), "sendCmd payload length");
    var sent: protocol.RobotCmd = undefined;
    @memcpy(std.mem.asBytes(&sent), frame.payload);
    try check(sent.joint_cmd[0].position == protocol.joint_pos_upper[0], "sendCmd clips HipX to upper limit");
    try check(sent.joint_cmd[1].position == -1.0, "sendCmd keeps in-range HipY");
    try check(sent.joint_cmd[2].position == protocol.joint_pos_lower[2], "sendCmd clips Knee to lower limit");
    try check(sent.joint_cmd[5].position == 0.0, "sendCmd leaves kp == 0 Knee unclipped");
    try check(sent.joint_cmd[11].kp == 42, "sendCmd keeps gains");

    sender.clip_joint_limits = false;
    sender.sendCmd(&command);
    const raw_packet = try receive(listener.fd, &buffer, 1000);
    const raw_frame = protocol.decodeFrame(raw_packet) orelse return error.TestFailed;
    try check(std.mem.eql(u8, raw_frame.payload, std.mem.asBytes(&command)), "sendCmd unclipped when clip_joint_limits = false");
    sender.clip_joint_limits = true;

    sender.setCmd(0x1234, 0x5678);
    const value_packet = try receive(listener.fd, &buffer, 1000);
    const value_frame = protocol.decodeFrame(value_packet) orelse return error.TestFailed;
    try check(value_frame.code == 0x1234, "setCmd code");
    try check(value_frame.kind == .single_value, "setCmd kind");
    try check(value_frame.arg == 0x5678, "setCmd value");
    try check(value_frame.payload.len == 0, "setCmd payload");

    sender.controlGet(.sdk);
    const control_packet = try receive(listener.fd, &buffer, 1000);
    const control_frame = protocol.decodeFrame(control_packet) orelse return error.TestFailed;
    try check(control_frame.code == protocol.cmd_acquire_control, "controlGet sdk code");
    try check(control_frame.kind == .single_value, "controlGet sdk kind");
    try check(control_frame.arg == 0, "controlGet sdk value");

    sender.allJointBackZero();
    const zero_packet = try receive(listener.fd, &buffer, 1000);
    const zero_frame = protocol.decodeFrame(zero_packet) orelse return error.TestFailed;
    try check(zero_frame.code == protocol.cmd_all_joint_back_zero, "allJointBackZero code");
    try check(zero_frame.kind == .single_value, "allJointBackZero kind");
    try check(zero_frame.arg == 0, "allJointBackZero value");

    // Verify controlGet(.robot) sends damping (kd = 5.0) for 2 s, then 0x113.
    sender.controlGet(.robot);
    const damp_packet = try receive(listener.fd, &buffer, 1000);
    const damp_frame = protocol.decodeFrame(damp_packet) orelse return error.TestFailed;
    try check(damp_frame.code == protocol.cmd_send_cmd, "controlGet robot damping code");
    try check(damp_frame.kind == .multi_value, "controlGet robot damping kind");
    try check(damp_frame.payload.len == @sizeOf(protocol.RobotCmd), "controlGet robot damping len");
    var damping_cmd: protocol.RobotCmd = undefined;
    @memcpy(std.mem.asBytes(&damping_cmd), damp_frame.payload);
    for (damping_cmd.joint_cmd) |joint| {
        try check(joint.position == 0 and joint.velocity == 0 and joint.torque == 0 and joint.kp == 0, "damping zero fields");
        try check(joint.kd == 5.0, "damping kd == 5.0");
    }

    const release_packet = try receive(listener.fd, &buffer, 1000);
    const release_frame = protocol.decodeFrame(release_packet) orelse return error.TestFailed;
    try check(release_frame.code == protocol.cmd_release_control, "controlGet robot release code");
    try check(release_frame.kind == .single_value, "controlGet robot release kind");
    try check(release_frame.arg == 0, "controlGet robot release value");

    std.debug.print("ok sender\n", .{});
}

fn testReceiver() !void {
    const sender_fd_rc = linux.socket(linux.AF.INET, linux.SOCK.DGRAM, 0);
    if (linux.errno(sender_fd_rc) != .SUCCESS) return error.Socket;
    const sender_fd: linux.fd_t = @intCast(sender_fd_rc);
    defer _ = linux.close(sender_fd);

    // Bind an ephemeral loopback port so live robot streams on 43897 cannot
    // interfere with this test.
    var receiver = try sdk.Receiver.initOn("127.0.0.1", 0);
    defer receiver.deinit();
    const port = try receiver.boundPort();

    try receiver.start();
    // Register callback after start() to verify thread-safe registration.
    receiver.registerCallback(onUpdate, &updates);

    var state = std.mem.zeroes(protocol.RobotData);
    state.tick = 99;
    state.imu.buffer_float[0] = 1.25;
    state.joint_data.joint_data[3].position = -0.5;
    state.contact_force.leg_force[7] = 12.5;

    var buffer: [protocol.header_size + protocol.max_payload]u8 = undefined;
    const frame = try protocol.encodeFrame(
        &buffer,
        protocol.cmd_state_update,
        @sizeOf(protocol.RobotData),
        .multi_value,
        std.mem.asBytes(&state),
    );
    try sendTo(sender_fd, loopbackAddress(port), frame);

    var waited_ms: usize = 0;
    while (updates.load(.acquire) == 0 and waited_ms < 1000) : (waited_ms += 10) {
        sleepMs(10);
    }
    try check(updates.load(.acquire) > 0, "receiver callback");

    const received = receiver.getState();
    try check(received.tick == 99, "received tick");
    try check(received.imu.angleRoll() == 1.25, "received imu");
    try check(received.joint_data.frLeg()[0].position == -0.5, "received joint");
    try check(received.contact_force.hlLeg()[1] == 12.5, "received force");

    // Registration from another thread waits for the running callback.
    receiver.registerCallback(onSlowUpdate, null);
    try sendTo(sender_fd, loopbackAddress(port), frame);
    waited_ms = 0;
    while (!slow_started.load(.acquire) and waited_ms < 1000) : (waited_ms += 1) sleepMs(1);
    try check(slow_started.load(.acquire), "slow callback started");
    receiver.registerCallback(null, null);
    try check(slow_finished.load(.acquire), "registerCallback waits for the running callback");

    // Registration from inside a callback must not deadlock.
    receiver.registerCallback(onSelfUnregister, &receiver);
    try sendTo(sender_fd, loopbackAddress(port), frame);
    try sendTo(sender_fd, loopbackAddress(port), frame);
    sleepMs(100);
    try check(self_unregister_calls.load(.acquire) == 1, "callback can unregister itself");

    std.debug.print("ok receiver\n", .{});
}

fn testTimer() !void {
    var timer = try sdk.Timer.init(1);
    const start = timer.currentTime();

    var ticks: usize = 0;
    while (ticks < 1000) : (ticks += 1) timer.wait();

    const elapsed = timer.intervalTime(start);
    try check(elapsed >= 0.9 and elapsed <= 2.0, "timer 1 kHz pacing");

    // Simulate a 200 ms blocking call (like robotStateInit) after Timer.init:
    // missed ticks must be drained in one step, never replayed as a burst.
    var delayed = try sdk.Timer.init(1);
    sleepMs(200);
    const delayed_start = delayed.currentTime();
    var delayed_ticks: usize = 0;
    while (delayed_ticks < 200) : (delayed_ticks += 1) delayed.wait();
    const delayed_elapsed = delayed.intervalTime(delayed_start);
    try check(delayed_elapsed >= 0.18 and delayed_elapsed <= 0.5, "timer no catch-up burst");

    // Intervals >= 1000 ms must also be accepted.
    _ = try sdk.Timer.init(1000);

    std.debug.print(
        "ok timer ({d:.3}s for 1000 ticks, {d:.3}s after 200ms stall)\n",
        .{ elapsed, delayed_elapsed },
    );
}

pub fn main() !void {
    try testSender();
    try testReceiver();
    try testTimer();
    std.debug.print("ok all\n", .{});
}
