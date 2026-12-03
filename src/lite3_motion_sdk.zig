//! Jueying Lite3 Motion SDK — Zig bindings to the official DeepRobotics
//! shared library, without the old C ABI wrapper.
//!
//! Import this module and use `Sender`, `Receiver` and `Timer`.

pub const types = @import("types.zig");
pub const vendor = @import("vendor.zig");
pub const timer = @import("timer.zig");
pub const motion = @import("motion.zig");

pub const JointData = types.JointData;
pub const LegData = types.LegData;
pub const JointCmd = types.JointCmd;
pub const RobotCmd = types.RobotCmd;
pub const ImuData = types.ImuData;
pub const ContactForce = types.ContactForce;
pub const RobotData = types.RobotData;

pub const ControlMode = types.ControlMode;
pub const default_ip = types.default_ip;
pub const default_port = types.default_port;

pub const Sender = vendor.Sender;
pub const Receiver = vendor.Receiver;
pub const Timer = timer.Timer;

pub const k_degree2_radian = motion.k_degree2_radian;

pub const preStandUp = motion.preStandUp;
pub const standUp = motion.standUp;
pub const getInitData = motion.getInitData;
pub const cubicSpline = motion.cubicSpline;
