//! Lite3 stand-up demo using the official DeepRobotics shared library.
//!
//! Run it with the robot suspended on a test stand: the first stage moves all
//! twelve joints. Keep people clear and be ready to stop `jy_exe`.

const std = @import("std");
const sdk = @import("lite3_motion_sdk");

pub fn main() !void {
    // Constructing the receiver starts the vendor thread and binds 43897.
    var receiver: sdk.Receiver = undefined;
    receiver.init();

    var sender: sdk.Sender = undefined;
    try sender.init(sdk.default_ip, sdk.default_port);
    defer sender.deinit();

    var timer = try sdk.Timer.init(1);
    var robot_joint_cmd = std.mem.zeroes(sdk.RobotCmd);

    // Zero all joints and take control. This blocks for about seven seconds,
    // which also gives the receive thread time to come up.
    sender.robotStateInit();

    const start_time = timer.currentTime();
    var state = receiver.snapshot();
    sdk.getInitData(state.joint_data, 0.0);

    // The vendor callback only latches the first 0x0906 state packet. The
    // demo only needs the same latch, so watch the IMU timestamp instead of
    // constructing a libstdc++ std::function for RegisterCallBack.
    var state_seen = state.tick != 0 or state.imu.timestamp != 0;

    var time_tick: i32 = 0;
    while (true) {
        timer.wait();
        const now_time = timer.intervalTime(start_time);
        time_tick += 1;

        state = receiver.snapshot();
        if (state.tick != 0 or state.imu.timestamp != 0) state_seen = true;

        if (time_tick < 1000) {
            sdk.preStandUp(&robot_joint_cmd, now_time, &state);
        }
        if (time_tick == 1000) {
            sdk.getInitData(state.joint_data, now_time);
        }
        if (time_tick >= 1000) {
            sdk.standUp(&robot_joint_cmd, now_time, &state);
        }
        if (time_tick >= 10000) {
            sender.controlGet(.robot);
            break;
        }

        // Only send after the robot has reported state at least once.
        if (state_seen) sender.sendCmd(&robot_joint_cmd);
    }
}
