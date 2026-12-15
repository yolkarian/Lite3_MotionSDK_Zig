//! Jueying Lite3 Motion SDK — pure Zig, no vendor shared libraries.
//!
//! Public entry point. Import this module and use `Sender`, `Receiver`,
//! `Timer` plus the optional demo helpers (`preStandUp`, `standUp`, ...).

pub const protocol = @import("protocol.zig");
pub const sdk = @import("sdk.zig");
pub const motion = @import("motion.zig");

pub const JointData = protocol.JointData;
pub const LegData = protocol.LegData;
pub const JointCmd = protocol.JointCmd;
pub const RobotCmd = protocol.RobotCmd;
pub const ImuData = protocol.ImuData;
pub const ContactForce = protocol.ContactForce;
pub const RobotData = protocol.RobotData;

pub const joint_pos_lower = protocol.joint_pos_lower;
pub const joint_pos_upper = protocol.joint_pos_upper;

pub const ControlMode = protocol.ControlMode;
pub const CommandType = protocol.CommandType;

pub const Sender = sdk.Sender;
pub const Receiver = sdk.Receiver;
pub const Timer = sdk.Timer;
pub const MessageCallback = sdk.MessageCallback;

pub const cmd_state_update = protocol.cmd_state_update;
pub const cmd_send_cmd = protocol.cmd_send_cmd;
pub const cmd_release_control = protocol.cmd_release_control;
pub const cmd_acquire_control = protocol.cmd_acquire_control;
pub const cmd_all_joint_back_zero = protocol.cmd_all_joint_back_zero;

pub const k_degree2_radian = motion.k_degree2_radian;

pub const preStandUp = motion.preStandUp;
pub const standUp = motion.standUp;
pub const getInitData = motion.getInitData;
pub const cubicSpline = motion.cubicSpline;
pub const swingToAngle = motion.swingToAngle;
