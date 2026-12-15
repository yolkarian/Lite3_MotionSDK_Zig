//! Wire protocol of the Jueying Lite3 Motion SDK.
//!
//! Recovered from `libdeeprobotics_legged_sdk_*.so` (no vendor source is
//! published). Every frame is a 12-byte little-endian header followed by an
//! optional payload:
//!
//!   offset 0  u32  command code
//!   offset 4  u32  value (type = 0) or payload size (type = 1)
//!   offset 8  u8   type: 0 = single value, 1 = parameter block
//!   offset 9  u24  message counter (3 bytes; the vendor SDK always sends 0)
//!   offset 12 ...  payload
//!
//! The robot accepts commands on UDP port 43893 and uploads state to UDP
//! port 43897 of the configured host.

const std = @import("std");

pub const header_size = 12;
pub const max_payload = 1024;

/// Command sent by the robot with a `RobotData` payload.
pub const cmd_state_update: u32 = 0x0906;
/// Command that carries a 240-byte `RobotCmd` payload.
pub const cmd_send_cmd: u32 = 0x111;
/// Give control back to the robot's own motion program.
pub const cmd_release_control: u32 = 0x113;
/// Acquire control for the SDK.
pub const cmd_acquire_control: u32 = 0x114;
/// Move every joint back to zero.
pub const cmd_all_joint_back_zero: u32 = 0x31010c05;

pub const default_ip = "192.168.1.120";
pub const default_port: u16 = 43893;
pub const receive_port: u16 = 43897;

pub const ControlMode = enum(u32) {
    robot = 1,
    sdk = 2,
};

pub const CommandType = enum(u8) {
    single_value = 0,
    multi_value = 1,
};

pub const JointData = extern struct {
    position: f32,
    velocity: f32,
    torque: f32,
    temperature: f32,
};

pub const LegData = extern struct {
    joint_data: [12]JointData,

    pub fn flLeg(self: *const LegData) *const [3]JointData {
        return self.joint_data[0..3];
    }
    pub fn frLeg(self: *const LegData) *const [3]JointData {
        return self.joint_data[3..6];
    }
    pub fn hlLeg(self: *const LegData) *const [3]JointData {
        return self.joint_data[6..9];
    }
    pub fn hrLeg(self: *const LegData) *const [3]JointData {
        return self.joint_data[9..12];
    }
};

pub const JointCmd = extern struct {
    position: f32,
    velocity: f32,
    torque: f32,
    kp: f32,
    kd: f32,
};

/// Lite3 joint position limits (rad) per leg, ordered HipX, HipY, Knee.
/// Same values as DeepRobotics Lite3_rl_deploy `lite3_control_parameters.cpp`;
/// HipX is symmetric, so all four legs share them.
pub const joint_pos_lower = [3]f32{ -0.530, -3.500, 0.349 };
pub const joint_pos_upper = [3]f32{ 0.530, 0.320, 2.800 };

pub const RobotCmd = extern struct {
    joint_cmd: [12]JointCmd,

    pub fn flLeg(self: *RobotCmd) *[3]JointCmd {
        return self.joint_cmd[0..3];
    }
    pub fn frLeg(self: *RobotCmd) *[3]JointCmd {
        return self.joint_cmd[3..6];
    }
    pub fn hlLeg(self: *RobotCmd) *[3]JointCmd {
        return self.joint_cmd[6..9];
    }
    pub fn hrLeg(self: *RobotCmd) *[3]JointCmd {
        return self.joint_cmd[9..12];
    }

    /// Clips `position` into `joint_pos_lower`..`joint_pos_upper` for joints
    /// with position gain (`kp != 0`). Joints with `kp == 0` (zero-torque,
    /// damping, velocity or pure torque control), other fields and NaN targets
    /// are left unchanged.
    pub fn clipJointLimits(self: *RobotCmd) void {
        for (&self.joint_cmd, 0..) |*joint, index| {
            if (joint.kp == 0.0) continue;
            const lower = joint_pos_lower[index % 3];
            const upper = joint_pos_upper[index % 3];
            if (joint.position < lower) {
                joint.position = lower;
            } else if (joint.position > upper) {
                joint.position = upper;
            }
        }
    }
};

/// Layout of `ImuData::buffer_float`:
///   0..3 angle_roll / angle_pitch / angle_yaw (degrees)
///   3..6 angular_velocity_roll / pitch / yaw (rad/s on hardware; vendor header says deg/s)
///   6..9 acc_x / acc_y / acc_z (m/s^2)
pub const ImuData = extern struct {
    timestamp: i32,
    buffer_float: [9]f32,

    pub fn angleRoll(self: *const ImuData) f32 {
        return self.buffer_float[0];
    }
    pub fn anglePitch(self: *const ImuData) f32 {
        return self.buffer_float[1];
    }
    pub fn angleYaw(self: *const ImuData) f32 {
        return self.buffer_float[2];
    }
    pub fn angularVelocityRoll(self: *const ImuData) f32 {
        return self.buffer_float[3];
    }
    pub fn angularVelocityPitch(self: *const ImuData) f32 {
        return self.buffer_float[4];
    }
    pub fn angularVelocityYaw(self: *const ImuData) f32 {
        return self.buffer_float[5];
    }
    pub fn accX(self: *const ImuData) f32 {
        return self.buffer_float[6];
    }
    pub fn accY(self: *const ImuData) f32 {
        return self.buffer_float[7];
    }
    pub fn accZ(self: *const ImuData) f32 {
        return self.buffer_float[8];
    }
};

pub const ContactForce = extern struct {
    leg_force: [12]f64,

    pub fn flLeg(self: *const ContactForce) *const [3]f64 {
        return self.leg_force[0..3];
    }
    pub fn frLeg(self: *const ContactForce) *const [3]f64 {
        return self.leg_force[3..6];
    }
    pub fn hlLeg(self: *const ContactForce) *const [3]f64 {
        return self.leg_force[6..9];
    }
    pub fn hrLeg(self: *const ContactForce) *const [3]f64 {
        return self.leg_force[9..12];
    }
};

pub const RobotData = extern struct {
    tick: u32,
    imu: ImuData,
    joint_data: LegData,
    contact_force: ContactForce,
};

comptime {
    // These sizes are part of the wire format.
    std.debug.assert(@sizeOf(JointData) == 16);
    std.debug.assert(@sizeOf(LegData) == 192);
    std.debug.assert(@sizeOf(JointCmd) == 20);
    std.debug.assert(@sizeOf(RobotCmd) == 240);
    std.debug.assert(@sizeOf(ImuData) == 40);
    std.debug.assert(@sizeOf(ContactForce) == 96);
    std.debug.assert(@sizeOf(RobotData) == 336);
    std.debug.assert(@offsetOf(RobotData, "contact_force") == 240);
}

pub const Frame = struct {
    code: u32,
    arg: u32,
    kind: CommandType,
    payload: []const u8,
};

pub fn encodeFrame(
    buffer: []u8,
    code: u32,
    arg: u32,
    kind: CommandType,
    payload: []const u8,
) error{ PayloadTooLarge, BufferTooSmall }![]u8 {
    if (payload.len > max_payload) return error.PayloadTooLarge;
    if (buffer.len < header_size + payload.len) return error.BufferTooSmall;

    std.mem.writeInt(u32, buffer[0..4], code, .little);
    std.mem.writeInt(u32, buffer[4..8], arg, .little);
    buffer[8] = @backingInt(kind);
    buffer[9] = 0;
    buffer[10] = 0;
    buffer[11] = 0;
    @memcpy(buffer[header_size..][0..payload.len], payload);

    return buffer[0 .. header_size + payload.len];
}

pub fn decodeFrame(packet: []const u8) ?Frame {
    if (packet.len < header_size) return null;
    const kind: CommandType = switch (packet[8]) {
        0 => .single_value,
        1 => .multi_value,
        else => return null,
    };

    return .{
        .code = std.mem.readInt(u32, packet[0..4], .little),
        .arg = std.mem.readInt(u32, packet[4..8], .little),
        .kind = kind,
        .payload = packet[header_size..],
    };
}

pub fn decodeRobotData(frame: Frame) ?RobotData {
    if (frame.kind != .multi_value) return null;
    if (frame.payload.len < @sizeOf(RobotData)) return null;

    var state: RobotData = undefined;
    @memcpy(std.mem.asBytes(&state), frame.payload[0..@sizeOf(RobotData)]);
    return state;
}
