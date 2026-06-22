const sdk = @import("lite3_motion_sdk");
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
    var robot_joint_cmd = std.mem.zeroes(sdk.RobotCmd);

    const send_cmd = sdk.Sender_create();
    defer sdk.Sender_destroy(send_cmd);

    const set_timer = sdk.DRTimer_create();
    defer sdk.DRTimer_destroy(set_timer);

    const robot_data_recv = sdk.Receiver_create();
    defer sdk.Receiver_destroy(robot_data_recv);

    sdk.Receiver_registerCallback(robot_data_recv, OnMessageUpdate, &is_message_updated_);

    const robot_data = sdk.Receiver_getState(robot_data_recv);

    sdk.Receiver_startWork(robot_data_recv);
    sdk.DRTimer_init(set_timer, 1);
    sdk.Sender_robotStateInit(send_cmd);

    const start_time = sdk.DRTimer_getCurrentTime(set_timer);

    sdk.getInitData(robot_data.*.joint_data, 0.0);

    var time_tick: i32 = 0;

    while (true) {
        if (sdk.DRTimer_interrupt(set_timer)) {
            continue;
        }
        const now_time = sdk.DRTimer_getIntervalTime(set_timer, start_time);
        time_tick += 1;
        switch (time_tick) {
            0...999 => sdk.preStandUp(&robot_joint_cmd, now_time, robot_data),
            1000 => sdk.getInitData(robot_data.*.joint_data, now_time),
            1001...10000 => sdk.standUp(&robot_joint_cmd, now_time, robot_data),
            else => {
                sdk.Sender_controlGet(send_cmd, sdk.ROBOT);
                break;
            },
        }
        if (is_message_updated_) {
            sdk.Sender_sendCmd(send_cmd, &robot_joint_cmd);
        }
    }
    return;
}
