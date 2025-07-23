const motion_sdk = @import("motion_sdk");
const motionexample = @import("motionexample");
const std = @import("std");

var is_message_updated_ = false;

pub export fn OnMessageUpdate(code: i32, ptr: ?*anyopaque) void {
    if (ptr) |ptr_| {
        if (code == 0x0906) {
            const value: *bool = @ptrCast(ptr_);
            value.* = true;
        }
    }
}

pub fn main() void {
    // Init
    var robot_joint_cmd = std.mem.zeroes(motion_sdk.RobotCmd);
    // for compatiblity, ptr casting is needed
    const robot_joint_cmd_example: [*c]motionexample.RobotCmd = @ptrCast(&robot_joint_cmd);

    const send_cmd = motion_sdk.Sender_create();
    defer motion_sdk.Sender_destroy(send_cmd);

    const set_timer = motion_sdk.DRTimer_create();
    defer motion_sdk.DRTimer_destroy(set_timer);

    const robot_data_recv = motion_sdk.Receiver_create();
    defer motion_sdk.Receiver_destroy(robot_data_recv);

    motion_sdk.Receiver_registerCallback(robot_data_recv, OnMessageUpdate, &is_message_updated_);

    // For compatiblity
    const robot_data = motion_sdk.Receiver_getState(robot_data_recv);
    const robot_data_example: [*c]motionexample.RobotData = @ptrCast(robot_data);

    motion_sdk.Receiver_startWork(robot_data_recv);
    motion_sdk.DRTimer_init(set_timer, 1);
    motion_sdk.Sender_robotStateInit(send_cmd);

    const start_time = motion_sdk.DRTimer_getCurrentTime(set_timer);

    motionexample.getInitData(robot_data_example.*.joint_data, 0.0);

    var time_tick: i32 = 0;

    while (true) {
        if (motion_sdk.DRTimer_interrupt(set_timer)) {
            continue;
        }
        const now_time = motion_sdk.DRTimer_getIntervalTime(set_timer, start_time);
        time_tick += 1;
        switch (time_tick) {
            0...999 => motionexample.preStandUp(robot_joint_cmd_example, now_time, robot_data_example),
            1000 => motionexample.getInitData(robot_data_example.*.joint_data, now_time),
            1001...10000 => motionexample.standUp(robot_joint_cmd_example, now_time, robot_data_example),
            else => {
                motion_sdk.Sender_controlGet(send_cmd, motion_sdk.ROBOT);
                break;
            },
        }
        if (is_message_updated_) {
            motion_sdk.Sender_sendCmd(send_cmd, &robot_joint_cmd);
        }
    }
    return;
}
