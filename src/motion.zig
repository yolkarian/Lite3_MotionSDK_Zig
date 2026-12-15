//! Pure Zig port of the original `src/motionexample.cpp` demo helpers.
//! Eigen was only used as a three-element vector, so plain arrays replace it.

const protocol = @import("protocol.zig");

/// Vendor compat: the vendor demo's truncated pi, kept so poses match its numbers.
pub const k_degree2_radian: f64 = 3.1415926 / 180.0;

const Vec3 = [3]f64;
pub const control_cycle: f64 = 0.001;

// Vendor compat: module-level state as in `motionexample.cpp`; not thread-safe,
// one motion sequence at a time.
var goal_angle_fl: Vec3 = .{ 0, 0, 0 };
var goal_angle_fr: Vec3 = .{ 0, 0, 0 };
var goal_angle_hl: Vec3 = .{ 0, 0, 0 };
var goal_angle_hr: Vec3 = .{ 0, 0, 0 };

var init_angle_fl: Vec3 = .{ 0, 0, 0 };
var init_angle_fr: Vec3 = .{ 0, 0, 0 };
var init_angle_hl: Vec3 = .{ 0, 0, 0 };
var init_angle_hr: Vec3 = .{ 0, 0, 0 };

var init_time: f64 = 0;

pub fn swingToAngle(
    initial_angle: Vec3,
    final_angle: Vec3,
    total_time: f64,
    run_time: f64,
    cycle_time: f64,
    leg: usize,
    cmd: *protocol.RobotCmd,
) void {
    var goal_angle: Vec3 = undefined;
    var goal_angle_next: Vec3 = undefined;
    // Vendor compat: `goal_angle_next2` is computed but unused, as in `SwingToAngle`.
    var goal_angle_next2: Vec3 = undefined;

    for (0..3) |joint| {
        cubicSpline(
            initial_angle[joint],
            0,
            final_angle[joint],
            0,
            run_time,
            cycle_time,
            total_time,
            &goal_angle[joint],
            &goal_angle_next[joint],
            &goal_angle_next2[joint],
        );
    }

    const first = 3 * leg;
    for (0..3) |joint| {
        cmd.joint_cmd[first + joint].kp = 60;
        cmd.joint_cmd[first + joint].kd = 0.7;
        cmd.joint_cmd[first + joint].position = @floatCast(goal_angle[joint]);
        cmd.joint_cmd[first + joint].velocity = @floatCast(
            (goal_angle_next[joint] - goal_angle[joint]) / cycle_time,
        );
    }
    // Vendor compat: every call zeroes the torque of all 12 joints, not just this leg.
    for (0..12) |joint| {
        cmd.joint_cmd[joint].torque = 0;
    }
}

fn swingAllLegs(cmd: *protocol.RobotCmd, run_time: f64, total_time: f64) void {
    swingToAngle(init_angle_fl, goal_angle_fl, total_time, run_time, control_cycle, 0, cmd);
    swingToAngle(init_angle_fr, goal_angle_fr, total_time, run_time, control_cycle, 1, cmd);
    swingToAngle(init_angle_hl, goal_angle_hl, total_time, run_time, control_cycle, 2, cmd);
    swingToAngle(init_angle_hr, goal_angle_hr, total_time, run_time, control_cycle, 3, cmd);
}

/// Spend one second putting the legs away and preparing to stand up.
pub fn preStandUp(
    cmd: *protocol.RobotCmd,
    time: f64,
    data_state: *const protocol.RobotData,
) void {
    _ = data_state; // Vendor compat: parameter kept from the vendor signature, unused.

    const standup_time: f64 = 1.0;
    const angle = 0.0 * k_degree2_radian;
    const pitch = -70.0 * k_degree2_radian;
    const knee = 150.0 * k_degree2_radian;

    goal_angle_fl = .{ angle, pitch, knee };
    goal_angle_fr = .{ angle, pitch, knee };
    goal_angle_hl = .{ angle, pitch, knee };
    goal_angle_hr = .{ angle, pitch, knee };

    if (time <= init_time + standup_time) {
        swingAllLegs(cmd, time - init_time, standup_time);
    }
}

/// Spend 1.5 s standing, then hold the final pose.
pub fn standUp(
    cmd: *protocol.RobotCmd,
    time: f64,
    data_state: *const protocol.RobotData,
) void {
    _ = data_state; // Vendor compat: parameter kept from the vendor signature, unused.

    const standup_time: f64 = 1.5;
    const angle = 0.0 * k_degree2_radian;
    const pitch = -42.0 * k_degree2_radian;
    const knee = 78.0 * k_degree2_radian;

    goal_angle_fl = .{ angle, pitch, knee };
    goal_angle_fr = .{ angle, pitch, knee };
    goal_angle_hl = .{ angle, pitch, knee };
    goal_angle_hr = .{ angle, pitch, knee };

    if (time <= init_time + standup_time) {
        swingAllLegs(cmd, time - init_time, standup_time);
        return;
    }

    for (0..12) |joint| {
        cmd.joint_cmd[joint].torque = 0;
        cmd.joint_cmd[joint].kp = 80;
        cmd.joint_cmd[joint].kd = 0.7;
    }
    for (0..4) |leg| {
        cmd.joint_cmd[3 * leg].position = @floatCast(angle);
        cmd.joint_cmd[3 * leg + 1].position = @floatCast(pitch);
        cmd.joint_cmd[3 * leg + 2].position = @floatCast(knee);
        cmd.joint_cmd[3 * leg].velocity = 0;
        cmd.joint_cmd[3 * leg + 1].velocity = 0;
        cmd.joint_cmd[3 * leg + 2].velocity = 0;
    }
}

/// Record the current joint angles and timestamp before a motion stage.
pub fn getInitData(data: protocol.LegData, time: f64) void {
    init_time = time;
    init_angle_fl[0] = data.joint_data[0].position;
    init_angle_fl[1] = data.joint_data[1].position;
    init_angle_fl[2] = data.joint_data[2].position;

    init_angle_fr[0] = data.joint_data[3].position;
    init_angle_fr[1] = data.joint_data[4].position;
    init_angle_fr[2] = data.joint_data[5].position;

    init_angle_hl[0] = data.joint_data[6].position;
    init_angle_hl[1] = data.joint_data[7].position;
    init_angle_hl[2] = data.joint_data[8].position;

    init_angle_hr[0] = data.joint_data[9].position;
    init_angle_hr[1] = data.joint_data[10].position;
    init_angle_hr[2] = data.joint_data[11].position;
}

/// Cubic interpolation for one joint.
pub fn cubicSpline(
    init_position: f64,
    init_velocity: f64,
    goal_position: f64,
    goal_velocity: f64,
    run_time: f64,
    cycle_time: f64,
    total_time: f64,
    sub_goal_position: *f64,
    sub_goal_position_next: *f64,
    sub_goal_position_next2: *f64,
) void {
    const total_time_2 = total_time * total_time;
    const total_time_3 = total_time_2 * total_time;

    const a = (goal_velocity * total_time - 2 * goal_position +
        init_velocity * total_time + 2 * init_position) / total_time_3;
    const b = (3 * goal_position - goal_velocity * total_time -
        2 * init_velocity * total_time - 3 * init_position) / total_time_2;
    const c = init_velocity;
    const d = init_position;

    var time = run_time;
    if (time > total_time) time = total_time;
    sub_goal_position.* = a * time * time * time + b * time * time + c * time + d;

    if (time + cycle_time > total_time) time = total_time - cycle_time;
    const next = time + cycle_time;
    sub_goal_position_next.* = a * next * next * next + b * next * next + c * next + d;

    if (time + 2 * cycle_time > total_time) time = total_time - 2 * cycle_time;
    const next2 = time + 2 * cycle_time;
    sub_goal_position_next2.* = a * next2 * next2 * next2 + b * next2 * next2 + c * next2 + d;
}
