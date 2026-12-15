//! Host-side tests for the platform-independent parts of the SDK.

const std = @import("std");
const protocol = @import("protocol.zig");
const motion = @import("motion.zig");
const sdk = @import("sdk.zig");

test "wire struct sizes" {
    try std.testing.expectEqual(@as(usize, 240), @sizeOf(protocol.RobotCmd));
    try std.testing.expectEqual(@as(usize, 336), @sizeOf(protocol.RobotData));
}

test "clipJointLimits clips position targets only when kp != 0" {
    var cmd = std.mem.zeroes(protocol.RobotCmd);
    cmd.joint_cmd[0].position = 1.0; // FL HipX above upper, kp != 0
    cmd.joint_cmd[0].kp = 30;
    cmd.joint_cmd[2].kp = 30; // FL Knee at 0.0, below lower, kp != 0
    cmd.joint_cmd[4].position = -4.0; // FR HipY below lower, kp != 0
    cmd.joint_cmd[4].kp = 30;
    cmd.joint_cmd[5].position = 1.2; // FR Knee inside, kp != 0
    cmd.joint_cmd[5].kp = 30;
    cmd.joint_cmd[8].position = std.math.nan(f32); // HL Knee NaN, kp != 0
    cmd.joint_cmd[8].kp = 30;
    // HR Knee (index 11) has kp == 0, position == 0.0 -> must stay 0.0 (zero-torque/damping).
    cmd.joint_cmd[11].kd = 2.5;
    cmd.clipJointLimits();

    try std.testing.expectEqual(protocol.joint_pos_upper[0], cmd.joint_cmd[0].position);
    try std.testing.expectEqual(@as(f32, 30), cmd.joint_cmd[0].kp);
    try std.testing.expectEqual(protocol.joint_pos_lower[2], cmd.joint_cmd[2].position);
    try std.testing.expectEqual(protocol.joint_pos_lower[1], cmd.joint_cmd[4].position);
    try std.testing.expectEqual(@as(f32, 1.2), cmd.joint_cmd[5].position);
    try std.testing.expect(std.math.isNan(cmd.joint_cmd[8].position));
    try std.testing.expectEqual(@as(f32, 0.0), cmd.joint_cmd[11].position);
    try std.testing.expectEqual(@as(f32, 2.5), cmd.joint_cmd[11].kd);
}

test "parseIp4 accepts only plain dotted-decimal" {
    const address = try sdk.parseIp4("192.168.1.120");
    try std.testing.expectEqual([4]u8{ 192, 168, 1, 120 }, @as([4]u8, @bitCast(address.addr)));

    const invalid = [_][]const u8{
        "+192.168.1.120", "1_92.168.1.120", "192.168.1",  "192.168.1.120.1",
        "192..1.120",     "256.0.0.1",      "1234.0.0.1",
    };
    for (invalid) |text| {
        try std.testing.expectError(error.InvalidAddress, sdk.parseIp4(text));
    }
}

test "struct convenience accessors" {
    var data = std.mem.zeroes(protocol.RobotData);
    data.imu.buffer_float = .{ 1, 2, 3, 4, 5, 6, 7, 8, 9 };
    try std.testing.expectEqual(@as(f32, 1), data.imu.angleRoll());
    try std.testing.expectEqual(@as(f32, 2), data.imu.anglePitch());
    try std.testing.expectEqual(@as(f32, 3), data.imu.angleYaw());
    try std.testing.expectEqual(@as(f32, 4), data.imu.angularVelocityRoll());
    try std.testing.expectEqual(@as(f32, 5), data.imu.angularVelocityPitch());
    try std.testing.expectEqual(@as(f32, 6), data.imu.angularVelocityYaw());
    try std.testing.expectEqual(@as(f32, 7), data.imu.accX());
    try std.testing.expectEqual(@as(f32, 8), data.imu.accY());
    try std.testing.expectEqual(@as(f32, 9), data.imu.accZ());

    data.joint_data.joint_data[11].position = -1.5;
    try std.testing.expectEqual(@as(f32, -1.5), data.joint_data.hrLeg()[2].position);

    data.contact_force.leg_force[5] = 42.0;
    try std.testing.expectEqual(@as(f64, 42.0), data.contact_force.frLeg()[2]);

    var cmd = std.mem.zeroes(protocol.RobotCmd);
    cmd.hlLeg()[1].kp = 60.0;
    try std.testing.expectEqual(@as(f32, 60.0), cmd.joint_cmd[7].kp);
}

test "encode a RobotCmd frame" {
    var payload: [240]u8 = undefined;
    @memset(&payload, 0xab);

    var buffer: [protocol.header_size + protocol.max_payload]u8 = undefined;
    const frame = try protocol.encodeFrame(
        &buffer,
        protocol.cmd_send_cmd,
        payload.len,
        .multi_value,
        &payload,
    );

    try std.testing.expectEqual(@as(usize, 252), frame.len);
    try std.testing.expectEqualSlices(u8, &.{ 0x11, 0x01, 0x00, 0x00 }, frame[0..4]);
    try std.testing.expectEqualSlices(u8, &.{ 0xf0, 0x00, 0x00, 0x00 }, frame[4..8]);
    try std.testing.expectEqual(@as(u8, 1), frame[8]);
    try std.testing.expectEqual(@as(u8, 0), frame[9]);
    try std.testing.expectEqualSlices(u8, &payload, frame[12..]);
}

test "encode a single-value frame" {
    var buffer: [protocol.header_size + protocol.max_payload]u8 = undefined;
    const frame = try protocol.encodeFrame(
        &buffer,
        protocol.cmd_acquire_control,
        0,
        .single_value,
        &.{},
    );

    try std.testing.expectEqual(@as(usize, 12), frame.len);
    try std.testing.expectEqualSlices(u8, &.{ 0x14, 0x01, 0x00, 0x00 }, frame[0..4]);
    try std.testing.expectEqual(@as(u8, 0), frame[8]);
}

test "decode a state frame" {
    var packet: [protocol.header_size + @sizeOf(protocol.RobotData)]u8 = undefined;
    std.mem.writeInt(u32, packet[0..4], protocol.cmd_state_update, .little);
    std.mem.writeInt(u32, packet[4..8], @sizeOf(protocol.RobotData), .little);
    packet[8] = 1;
    packet[9] = 0;
    packet[10] = 0;
    packet[11] = 0;

    var state = std.mem.zeroes(protocol.RobotData);
    state.tick = 42;
    state.joint_data.joint_data[4].position = 1.25;
    state.contact_force.leg_force[11] = -3.5;
    @memcpy(packet[12..], std.mem.asBytes(&state));

    const frame = protocol.decodeFrame(&packet) orelse return error.TestUnexpectedResult;
    try std.testing.expectEqual(protocol.cmd_state_update, frame.code);
    try std.testing.expectEqual(protocol.CommandType.multi_value, frame.kind);

    const decoded = protocol.decodeRobotData(frame) orelse return error.TestUnexpectedResult;
    try std.testing.expectEqual(@as(u32, 42), decoded.tick);
    try std.testing.expectEqual(@as(f32, 1.25), decoded.joint_data.joint_data[4].position);
    try std.testing.expectEqual(@as(f64, -3.5), decoded.contact_force.leg_force[11]);
}

test "reject malformed frames" {
    try std.testing.expect(protocol.decodeFrame(&.{}) == null);
    const zeros: [12]u8 = @splat(0);
    const empty = protocol.decodeFrame(&zeros) orelse return error.TestUnexpectedResult;
    try std.testing.expectEqual(@as(u32, 0), empty.code);
    try std.testing.expectEqual(protocol.CommandType.single_value, empty.kind);

    var short: [24]u8 = @splat(0);
    std.mem.writeInt(u32, short[0..4], protocol.cmd_state_update, .little);
    short[8] = 1;
    const frame = protocol.decodeFrame(&short) orelse return error.TestUnexpectedResult;
    try std.testing.expect(protocol.decodeRobotData(frame) == null);
}

test "cubic spline endpoints" {
    const total_time = 1.0;
    var position: f64 = undefined;
    var next: f64 = undefined;
    var next2: f64 = undefined;

    motion.cubicSpline(
        0.1,
        0,
        1.0,
        0,
        0,
        0.001,
        total_time,
        &position,
        &next,
        &next2,
    );
    try std.testing.expectApproxEqAbs(@as(f64, 0.1), position, 1e-12);

    motion.cubicSpline(
        0.1,
        0,
        1.0,
        0,
        total_time,
        0.001,
        total_time,
        &position,
        &next,
        &next2,
    );
    try std.testing.expectApproxEqAbs(@as(f64, 1.0), position, 1e-12);
    try std.testing.expectApproxEqAbs(@as(f64, 1.0), next, 1e-12);
    try std.testing.expectApproxEqAbs(@as(f64, 1.0), next2, 1e-12);
}

test "preStandUp starts from the recorded pose" {
    var state = std.mem.zeroes(protocol.RobotData);
    state.joint_data.joint_data[1].position = 2.0;
    motion.getInitData(state.joint_data, 0.0);

    var cmd = std.mem.zeroes(protocol.RobotCmd);
    motion.preStandUp(&cmd, 0.0, &state);

    for (0..12) |joint| {
        const expected: f32 = if (joint == 1) 2.0 else 0;
        try std.testing.expectApproxEqAbs(expected, cmd.joint_cmd[joint].position, 1e-6);
        try std.testing.expectEqual(@as(f32, 60), cmd.joint_cmd[joint].kp);
        try std.testing.expectEqual(@as(f32, 0.7), cmd.joint_cmd[joint].kd);
        try std.testing.expectEqual(@as(f32, 0), cmd.joint_cmd[joint].torque);
    }
}

test "standUp holds the final pose after the ramp" {
    var state = std.mem.zeroes(protocol.RobotData);
    motion.getInitData(state.joint_data, 0.0);

    var cmd = std.mem.zeroes(protocol.RobotCmd);
    motion.standUp(&cmd, 10.0, &state);

    for (0..12) |joint| {
        try std.testing.expectEqual(@as(f32, 80), cmd.joint_cmd[joint].kp);
        try std.testing.expectEqual(@as(f32, 0.7), cmd.joint_cmd[joint].kd);
        try std.testing.expectEqual(@as(f32, 0), cmd.joint_cmd[joint].velocity);
    }
    try std.testing.expectApproxEqAbs(
        @as(f32, @floatCast(-42.0 * motion.k_degree2_radian)),
        cmd.joint_cmd[1].position,
        1e-6,
    );
    try std.testing.expectApproxEqAbs(
        @as(f32, @floatCast(78.0 * motion.k_degree2_radian)),
        cmd.joint_cmd[2].position,
        1e-6,
    );
}
