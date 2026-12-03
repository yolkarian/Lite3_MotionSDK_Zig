//! Host-side tests for the platform-independent parts of the SDK.

const std = @import("std");
const types = @import("types.zig");
const motion = @import("motion.zig");

test "wire struct sizes" {
    try std.testing.expectEqual(@as(usize, 240), @sizeOf(types.RobotCmd));
    try std.testing.expectEqual(@as(usize, 336), @sizeOf(types.RobotData));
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
    var state = std.mem.zeroes(types.RobotData);
    state.joint_data.joint_data[1].position = 2.0;
    motion.getInitData(state.joint_data, 0.0);

    var cmd = std.mem.zeroes(types.RobotCmd);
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
    var state = std.mem.zeroes(types.RobotData);
    motion.getInitData(state.joint_data, 0.0);

    var cmd = std.mem.zeroes(types.RobotCmd);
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
