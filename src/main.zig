//! Lite3 stand-up demo.
//!
//! Run it with the robot suspended on a test stand: the first stage moves all
//! twelve joints. Keep people clear and be ready to stop `jy_exe`.

const std = @import("std");
const sdk = @import("lite3_motion_sdk");

// Vendor compat: like `is_message_updated_` in the official `main.cpp`, set on
// the first 0x0906 packet and never cleared, so it does not detect stale data.
var is_message_updated = std.atomic.Value(bool).init(false);

fn onMessageUpdate(code: u32, user_data: ?*anyopaque) void {
    if (code != sdk.cmd_state_update) return;
    if (user_data) |pointer| {
        const updated: *std.atomic.Value(bool) = @ptrCast(@alignCast(pointer));
        updated.store(true, .release);
    }
}

pub fn main() !void {
    var sender = try sdk.Sender.initDefault();
    defer sender.deinit();

    var receiver = try sdk.Receiver.init();
    defer receiver.deinit();
    receiver.registerCallback(onMessageUpdate, &is_message_updated);
    try receiver.start();

    var timer = try sdk.Timer.init(1);

    var robot_joint_cmd = std.mem.zeroes(sdk.RobotCmd);

    // Zero all joints and take control. This blocks for about seven seconds.
    sender.robotStateInit();

    const start_time = timer.currentTime();
    var state = receiver.getState();
    sdk.getInitData(state.joint_data, 0.0);

    var time_tick: i32 = 0;
    while (true) {
        timer.wait();
        const now_time = timer.intervalTime(start_time);
        time_tick += 1;

        // Re-read the newest state every tick: the receive thread owns it.
        state = receiver.getState();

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
        if (is_message_updated.load(.acquire)) sender.sendCmd(&robot_joint_cmd);
    }
}
