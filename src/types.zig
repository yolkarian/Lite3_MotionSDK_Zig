//! Data types shared with the official DeepRobotics Lite3 Motion SDK.
//!
//! The layouts are the raw C++ struct layouts used by
//! `libdeeprobotics_legged_sdk_*.so`. They are asserted at compile time.

const std = @import("std");

pub const default_ip = "192.168.1.120";
pub const default_port: u16 = 43893;

pub const ControlMode = enum(u32) {
    robot = 1,
    sdk = 2,
};

pub const JointData = extern struct {
    position: f32,
    velocity: f32,
    torque: f32,
    temperature: f32,
};

pub const LegData = extern struct {
    joint_data: [12]JointData,
};

pub const JointCmd = extern struct {
    position: f32,
    velocity: f32,
    torque: f32,
    kp: f32,
    kd: f32,
};

pub const RobotCmd = extern struct {
    joint_cmd: [12]JointCmd,
};

/// Layout of `ImuData::buffer_float`:
///   0..3 angle_roll / angle_pitch / angle_yaw (degrees)
///   3..6 angular_velocity_roll / pitch / yaw (rad/s on hardware; vendor header says deg/s)
///   6..9 acc_x / acc_y / acc_z (m/s^2)
pub const ImuData = extern struct {
    timestamp: i32,
    buffer_float: [9]f32,
};

pub const ContactForce = extern struct {
    leg_force: [12]f64,
};

pub const RobotData = extern struct {
    tick: u32,
    imu: ImuData,
    joint_data: LegData,
    contact_force: ContactForce,
};

comptime {
    // These sizes are part of the vendor ABI.
    std.debug.assert(@sizeOf(JointData) == 16);
    std.debug.assert(@sizeOf(LegData) == 192);
    std.debug.assert(@sizeOf(JointCmd) == 20);
    std.debug.assert(@sizeOf(RobotCmd) == 240);
    std.debug.assert(@sizeOf(ImuData) == 40);
    std.debug.assert(@sizeOf(ContactForce) == 96);
    std.debug.assert(@sizeOf(RobotData) == 336);
    std.debug.assert(@offsetOf(RobotData, "contact_force") == 240);
}
