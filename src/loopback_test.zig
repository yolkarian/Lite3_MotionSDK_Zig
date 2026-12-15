//! Linux loopback test for the direct vendor bindings. No robot required.
//!
//!   zig build loopback -Dtarget=x86_64-linux-gnu
//!   zig-out/bin/lite3_loopback_test

const std = @import("std");
const linux = std.os.linux;
const sdk = @import("lite3_motion_sdk");

fn check(condition: bool, comptime message: []const u8) !void {
    if (!condition) {
        std.debug.print("FAIL: {s}\n", .{message});
        return error.TestFailed;
    }
}

fn address(ip: [4]u8, port: u16) linux.sockaddr.in {
    return .{
        .family = @intCast(linux.AF.INET),
        .port = std.mem.nativeToBig(u16, port),
        .addr = @bitCast(ip),
    };
}

fn bindLoopback() !struct { fd: linux.fd_t, port: u16 } {
    const rc = linux.socket(linux.AF.INET, linux.SOCK.DGRAM, 0);
    if (linux.errno(rc) != .SUCCESS) return error.Socket;
    const fd: linux.fd_t = @intCast(rc);
    errdefer _ = linux.close(fd);

    var addr = address(.{ 127, 0, 0, 1 }, 0);
    if (linux.errno(linux.bind(fd, @ptrCast(&addr), @sizeOf(linux.sockaddr.in))) != .SUCCESS) return error.Bind;

    var bound: linux.sockaddr.in = undefined;
    var len: linux.socklen_t = @sizeOf(linux.sockaddr.in);
    if (linux.errno(linux.getsockname(fd, @ptrCast(&bound), &len)) != .SUCCESS) return error.Getsockname;

    return .{ .fd = fd, .port = std.mem.bigToNative(u16, bound.port) };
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
    var source_length: linux.socklen_t = @sizeOf(linux.sockaddr);
    const rc = linux.recvfrom(fd, buffer.ptr, buffer.len, 0, &source, &source_length);
    if (linux.errno(rc) != .SUCCESS) return error.Receive;
    return buffer[0..@intCast(rc)];
}

fn sendTo(fd: linux.fd_t, target: linux.sockaddr.in, bytes: []const u8) !void {
    const rc = linux.sendto(
        fd,
        bytes.ptr,
        bytes.len,
        0,
        @ptrCast(&target),
        @sizeOf(linux.sockaddr.in),
    );
    if (linux.errno(rc) != .SUCCESS) return error.Send;
}

fn sleepMs(ms: u64) void {
    var request = linux.timespec{
        .sec = @intCast(ms / 1000),
        .nsec = @intCast((ms % 1000) * std.time.ns_per_ms),
    };
    _ = linux.nanosleep(&request, null);
}

fn headerInt(packet: []const u8, offset: usize) u32 {
    return std.mem.readInt(u32, packet[offset..][0..4], .little);
}

fn testSender() !void {
    const listener = try bindLoopback();
    defer _ = linux.close(listener.fd);

    var sender: sdk.Sender = undefined;
    try sender.init("127.0.0.1", listener.port);
    defer sender.deinit();

    var command = std.mem.zeroes(sdk.RobotCmd);
    command.joint_cmd[0].position = 1.5;
    command.joint_cmd[11].kp = 42;

    var buffer: [2048]u8 = undefined;

    sender.sendCmd(&command);
    const packet = try receive(listener.fd, &buffer, 1000);
    try check(headerInt(packet, 0) == 0x111, "sendCmd code");
    try check(headerInt(packet, 4) == @sizeOf(sdk.RobotCmd), "sendCmd size");
    try check(packet[8] == 1, "sendCmd type");
    try check(packet.len == 12 + @sizeOf(sdk.RobotCmd), "sendCmd length");
    try check(std.mem.eql(u8, packet[12..], std.mem.asBytes(&command)), "sendCmd payload");

    sender.controlGet(.sdk);
    const control_packet = try receive(listener.fd, &buffer, 1000);
    try check(headerInt(control_packet, 0) == 0x114, "controlGet code");
    try check(headerInt(control_packet, 4) == 0, "controlGet value");
    try check(control_packet[8] == 0, "controlGet type");
    try check(control_packet.len == 12, "controlGet length");

    sender.allJointBackZero();
    const zero_packet = try receive(listener.fd, &buffer, 1000);
    try check(headerInt(zero_packet, 0) == 0x31010c05, "allJointBackZero code");
    try check(zero_packet[8] == 0, "allJointBackZero type");
    try check(zero_packet.len == 12, "allJointBackZero length");

    std.debug.print("ok sender\n", .{});
}

// The vendor Receiver spawns a detached thread that writes into the object
// until process exit, so it must not live on a stack frame that returns.
var test_receiver: sdk.Receiver = undefined;

fn testReceiver() !void {
    const sender = try bindLoopback();
    defer _ = linux.close(sender.fd);

    test_receiver.init();

    var state = std.mem.zeroes(sdk.RobotData);
    state.tick = 99;
    state.imu.timestamp = 123;
    state.joint_data.joint_data[3].position = -0.5;
    state.contact_force.leg_force[7] = 12.5;

    var packet: [12 + @sizeOf(sdk.RobotData)]u8 = undefined;
    std.mem.writeInt(u32, packet[0..4], 0x0906, .little);
    std.mem.writeInt(u32, packet[4..8], @sizeOf(sdk.RobotData), .little);
    packet[8] = 1;
    packet[9] = 0;
    packet[10] = 0;
    packet[11] = 0;
    @memcpy(packet[12..], std.mem.asBytes(&state));

    const target = address(.{ 127, 0, 0, 1 }, 43897);
    var attempt: usize = 0;
    while (attempt < 500) : (attempt += 1) {
        try sendTo(sender.fd, target, &packet);

        var poll: usize = 0;
        while (poll < 20) : (poll += 1) {
            const received = test_receiver.snapshot();
            if (received.tick == 99) {
                try check(received.imu.timestamp == 123, "receiver imu");
                try check(received.joint_data.joint_data[3].position == -0.5, "receiver joint");
                try check(received.contact_force.leg_force[7] == 12.5, "receiver force");
                std.debug.print("ok receiver\n", .{});
                return;
            }
            var req = linux.timespec{ .sec = 0, .nsec = 200 * std.time.ns_per_us };
            _ = linux.nanosleep(&req, null);
        }
    }
    return error.NoState;
}

fn testTimer() !void {
    var timer = try sdk.Timer.init(1);
    const start = timer.currentTime();

    var ticks: usize = 0;
    while (ticks < 1000) : (ticks += 1) timer.wait();

    const elapsed = timer.intervalTime(start);
    try check(elapsed >= 0.9 and elapsed <= 2.0, "timer 1 kHz pacing");

    var delayed = try sdk.Timer.init(1);
    sleepMs(200);
    const delayed_start = delayed.currentTime();
    var delayed_ticks: usize = 0;
    while (delayed_ticks < 200) : (delayed_ticks += 1) delayed.wait();
    const delayed_elapsed = delayed.intervalTime(delayed_start);
    try check(delayed_elapsed >= 0.18 and delayed_elapsed <= 0.5, "timer no catch-up burst");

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
