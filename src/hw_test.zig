//! Staged hardware validation tool for the pure-Zig Lite3 Motion SDK.
//!
//! Run stages strictly in order, from read-only passive telemetry up to
//! controlled actuation:
//!
//!   stage0 | rx-passive        [READ-ONLY] verify 1 kHz 0x0906 state reception
//!   stage1 | timer-jitter      [READ-ONLY] verify 1 kHz pacing & stall recovery
//!   stage2 | safe-zero-torque  [ARMED]     acquire SDK, zero torque 2 s, release
//!   stage3 | safe-damping      [ARMED]     gentle kd ramp 0 -> 1.5 -> 0, release
//!   stage4 | safe-hold-pose    [ARMED]     hold current pose q_init with soft kp
//!   homing | joint-back-zero   [ARMED]     smooth pre-ramp (if calibrated) then 0x31010c05, monitor ~7 s
//!   stage5 | stand-cycle       [ARMED]     homing -> all four legs stand -> hold -> damping lie-down
//!   single-joint               [SUSPENDED] cubicSpline nudge on one joint
//!   stage6 | stand-up          [SUSPENDED or --dry-run] full stand-up sequence
//!
//! Stages 2-5 and homing require `--arm`. single-joint and stage6 require
//! `--arm --suspended` (unless `--dry-run` is passed to stage6).

const std = @import("std");
const linux = std.os.linux;
const sdk = @import("lite3_motion_sdk");
const protocol = sdk.protocol;

const leg_names = [4][]const u8{ "FL", "FR", "HL", "HR" };
const joint_names = [3][]const u8{ "HipX", "HipY", "Knee" };

// Lite3 joint limits come from the SDK (`protocol.joint_pos_lower/upper`).
// Telemetry may exceed them by this margin, as in Lite3_rl_deploy `idle_state.hpp`.
const joint_pos_lower = protocol.joint_pos_lower;
const joint_pos_upper = protocol.joint_pos_upper;
const joint_pos_margin: f32 = 0.10;

// Pre-homing folded pose (resting against the hip/knee stops, so it is
// mechanically stable even when damping/zero-torque is applied). Moving there
// first with a smooth trajectory avoids the fast swing that 0x31010c05 causes
// when the robot starts far away.
const pre_homing_pose = [12]f32{
    0.07,  -3.49, 2.74,
    -0.07, -3.49, 2.74,
    0.07,  -3.49, 2.74,
    -0.07, -3.49, 2.74,
};
const pre_homing_max_speed: f32 = 0.8; // rad/s peak of the cubic ramp

var g_stop_requested = std.atomic.Value(bool).init(false);
var g_rx_count = std.atomic.Value(u64).init(0);
var g_last_rx_ns = std.atomic.Value(u64).init(0);

fn onSignal(_: linux.SIG) callconv(.c) void {
    g_stop_requested.store(true, .release);
}

fn installSignalHandlers() void {
    const action = linux.Sigaction{
        .handler = .{ .handler = onSignal },
        .mask = linux.sigemptyset(),
        .flags = 0,
    };
    _ = linux.sigaction(.INT, &action, null);
    _ = linux.sigaction(.TERM, &action, null);
}

fn monotonicNs() u64 {
    var ts: linux.timespec = undefined;
    _ = linux.clock_gettime(.MONOTONIC, &ts);
    return @as(u64, @intCast(ts.sec)) * std.time.ns_per_s + @as(u64, @intCast(ts.nsec));
}

fn sleepMs(ms: u64) void {
    var req = linux.timespec{
        .sec = @intCast(ms / 1000),
        .nsec = @intCast((ms % 1000) * std.time.ns_per_ms),
    };
    while (linux.errno(linux.nanosleep(&req, &req)) == .INTR) {
        if (g_stop_requested.load(.acquire)) return;
    }
}

fn onStatePacket(code: u32, _: ?*anyopaque) void {
    if (code != protocol.cmd_state_update) return;
    g_last_rx_ns.store(monotonicNs(), .release);
    _ = g_rx_count.fetchAdd(1, .release);
}

const Stage = enum {
    stage0,
    stage1,
    stage2,
    stage3,
    stage4,
    homing,
    stage5,
    single_joint,
    stage6,
};

const Config = struct {
    stage: Stage,
    ip: []const u8 = protocol.default_ip,
    port: u16 = protocol.default_port,
    duration_s: ?f64 = null,
    arm: bool = false,
    suspended: bool = false,
    dry_run: bool = false,
    test_timeout: bool = false,
    leg: usize = 0, // FL
    joint: usize = 2, // Knee
    amp_rad: f64 = 0.15,
    kp: ?f32 = null,
};

const SafetyLimits = struct {
    max_rx_stale_ms: u64 = 100,
    max_joint_vel: f32 = 8.0,
    max_joint_torque_obs: f32 = 15.0,
    max_joint_temp: f32 = 75.0,
    max_cmd_kp: f32 = 40.0,
    max_cmd_kd: f32 = 5.0,
    max_cmd_torque: f32 = 15.0,
    max_track_error: ?f32 = null,
};

fn printUsage() void {
    std.debug.print(
        \\Usage: lite3_hw_test <stage> [options]
        \\
        \\Stages (run in order):
        \\  stage0 | rx-passive        [READ-ONLY] verify 1 kHz 0x0906 reception & decode
        \\  stage1 | timer-jitter      [READ-ONLY] verify 1 kHz Timer jitter & stall recovery
        \\  stage2 | safe-zero-torque  [ARMED]     controlGet(.sdk) -> zero torque -> controlGet(.robot)
        \\  stage3 | safe-damping      [ARMED]     pure kd ramp 0 -> 1.5 -> 0 -> controlGet(.robot)
        \\  stage4 | safe-hold-pose    [ARMED]     hold current pose q_init with gentle kp ramp
        \\  homing | joint-back-zero   [ARMED]     smooth pre-ramp to folded pose (if calibrated), then 0x31010c05, monitor ~7 s
        \\  stage5 | stand-cycle       [ARMED]     homing -> idle -> Lite3_rl_deploy stand (0,-0.8,1.6) -> hold -> damping lie-down
        \\  single-joint               [SUSPENDED] cubicSpline out-and-back on one joint
        \\  stage6 | stand-up          [SUSPENDED or --dry-run] SDK motionexample stand-up sequence
        \\
        \\Options:
        \\  --ip <ipv4>                Robot IP (default: 192.168.1.120)
        \\  --port <u16>               Robot UDP port (default: 43893)
        \\  --duration <sec>           Override duration for stages 0/2/3/4, homing monitor, stage5 hold
        \\  --arm                      Confirm sending commands to the robot (stages 2-6, homing, single-joint)
        \\  --suspended                Confirm robot is suspended on a test stand (single-joint, stage6)
        \\  --dry-run                  Stage 6 only: compute commands without sending UDP
        \\  --test-timeout             Stage 3 only: pause sending 1.5 s to verify onboard watchdog
        \\  --leg <fl|fr|hl|hr>        Target leg for single-joint (default: fl)
        \\  --joint <hipx|hipy|knee>   Target joint for single-joint (default: knee)
        \\  --amp <rad>                Amplitude for single-joint (default: 0.15, max: 0.35, clipped to joint limits)
        \\  --kp <float>               Proportional gain for stage4/single-joint (max: 40)
        \\
    , .{});
}

fn parseStage(text: []const u8) ?Stage {
    if (std.mem.eql(u8, text, "stage0") or std.mem.eql(u8, text, "rx-passive")) return .stage0;
    if (std.mem.eql(u8, text, "stage1") or std.mem.eql(u8, text, "timer-jitter")) return .stage1;
    if (std.mem.eql(u8, text, "stage2") or std.mem.eql(u8, text, "safe-zero-torque")) return .stage2;
    if (std.mem.eql(u8, text, "stage3") or std.mem.eql(u8, text, "safe-damping")) return .stage3;
    if (std.mem.eql(u8, text, "stage4") or std.mem.eql(u8, text, "safe-hold-pose")) return .stage4;
    if (std.mem.eql(u8, text, "homing") or std.mem.eql(u8, text, "joint-back-zero")) return .homing;
    if (std.mem.eql(u8, text, "stage5") or std.mem.eql(u8, text, "stand-cycle")) return .stage5;
    if (std.mem.eql(u8, text, "single-joint")) return .single_joint;
    if (std.mem.eql(u8, text, "stage6") or std.mem.eql(u8, text, "stand-up")) return .stage6;
    return null;
}

fn parseArgs(args: std.process.Args) !?Config {
    var iter = args.iterate();
    _ = iter.next(); // program name

    const first = iter.next() orelse {
        printUsage();
        return null;
    };
    if (std.mem.eql(u8, first, "-h") or std.mem.eql(u8, first, "--help")) {
        printUsage();
        return null;
    }

    var cfg = Config{
        .stage = parseStage(first) orelse {
            std.debug.print("Unknown stage: {s}\n\n", .{first});
            printUsage();
            return error.InvalidArgs;
        },
    };

    while (iter.next()) |arg| {
        if (std.mem.eql(u8, arg, "--arm")) {
            cfg.arm = true;
        } else if (std.mem.eql(u8, arg, "--suspended")) {
            cfg.suspended = true;
        } else if (std.mem.eql(u8, arg, "--dry-run")) {
            cfg.dry_run = true;
        } else if (std.mem.eql(u8, arg, "--test-timeout")) {
            cfg.test_timeout = true;
        } else if (std.mem.eql(u8, arg, "--ip")) {
            cfg.ip = iter.next() orelse return error.InvalidArgs;
        } else if (std.mem.eql(u8, arg, "--port")) {
            const val = iter.next() orelse return error.InvalidArgs;
            cfg.port = try std.fmt.parseInt(u16, val, 10);
        } else if (std.mem.eql(u8, arg, "--duration")) {
            const val = iter.next() orelse return error.InvalidArgs;
            cfg.duration_s = try std.fmt.parseFloat(f64, val);
        } else if (std.mem.eql(u8, arg, "--leg")) {
            const val = iter.next() orelse return error.InvalidArgs;
            if (std.mem.eql(u8, val, "fl")) cfg.leg = 0 else if (std.mem.eql(u8, val, "fr")) cfg.leg = 1 else if (std.mem.eql(u8, val, "hl")) cfg.leg = 2 else if (std.mem.eql(u8, val, "hr")) cfg.leg = 3 else return error.InvalidArgs;
        } else if (std.mem.eql(u8, arg, "--joint")) {
            const val = iter.next() orelse return error.InvalidArgs;
            if (std.mem.eql(u8, val, "hipx")) cfg.joint = 0 else if (std.mem.eql(u8, val, "hipy")) cfg.joint = 1 else if (std.mem.eql(u8, val, "knee")) cfg.joint = 2 else return error.InvalidArgs;
        } else if (std.mem.eql(u8, arg, "--amp")) {
            const val = iter.next() orelse return error.InvalidArgs;
            cfg.amp_rad = try std.fmt.parseFloat(f64, val);
        } else if (std.mem.eql(u8, arg, "--kp")) {
            const val = iter.next() orelse return error.InvalidArgs;
            cfg.kp = try std.fmt.parseFloat(f32, val);
        } else {
            std.debug.print("Unknown option: {s}\n", .{arg});
            return error.InvalidArgs;
        }
    }

    if (!std.math.isFinite(cfg.amp_rad) or cfg.amp_rad < 0.0 or cfg.amp_rad > 0.35) {
        std.debug.print("SAFETY REJECT: --amp must be in [0.0, 0.35] rad (got {d:.3})\n", .{cfg.amp_rad});
        return error.SafetyLimit;
    }
    if (cfg.kp) |kp| {
        if (!std.math.isFinite(kp) or kp < 0.0 or kp > 40.0) {
            std.debug.print("SAFETY REJECT: --kp must be in [0.0, 40.0] (got {d:.1})\n", .{kp});
            return error.SafetyLimit;
        }
    }
    if (cfg.duration_s) |duration| {
        if (!std.math.isFinite(duration) or duration <= 0.0 or duration > 600.0) {
            std.debug.print("SAFETY REJECT: --duration must be in (0, 600] s (got {d:.3})\n", .{duration});
            return error.SafetyLimit;
        }
    }
    if (cfg.dry_run and cfg.stage != .stage6) {
        std.debug.print("--dry-run is only supported by stage6\n", .{});
        return error.InvalidArgs;
    }
    if (cfg.test_timeout and cfg.stage != .stage3) {
        std.debug.print("--test-timeout is only supported by stage3\n", .{});
        return error.InvalidArgs;
    }
    return cfg;
}

/// A stage stopped by Ctrl-C must not report PASS.
fn failIfAborted() !void {
    if (g_stop_requested.load(.acquire)) {
        std.debug.print("ABORTED: stopped by signal before completion\n", .{});
        return error.Aborted;
    }
}

fn checkStateFinite(state: *const protocol.RobotData) !void {
    for (state.imu.buffer_float) |v| {
        if (!std.math.isFinite(v)) return error.NonFiniteTelemetry;
    }
    for (state.joint_data.joint_data) |j| {
        if (!std.math.isFinite(j.position) or
            !std.math.isFinite(j.velocity) or
            !std.math.isFinite(j.torque) or
            !std.math.isFinite(j.temperature))
        {
            return error.NonFiniteTelemetry;
        }
    }
    for (state.contact_force.leg_force) |f| {
        if (!std.math.isFinite(f)) return error.NonFiniteTelemetry;
    }
}

fn checkJointLimits(state: *const protocol.RobotData) usize {
    var out_of_range: usize = 0;
    for (0..4) |leg| {
        for (0..3) |joint| {
            const p = state.joint_data.joint_data[leg * 3 + joint].position;
            const lo = joint_pos_lower[joint] - joint_pos_margin;
            const hi = joint_pos_upper[joint] + joint_pos_margin;
            if (p < lo or p > hi) {
                std.debug.print(
                    "  CAL WARN: {s} {s} pos={d:.3} rad outside [{d:.3}, {d:.3}] (likely un-homed / needs 0x31010c05)\n",
                    .{ leg_names[leg], joint_names[joint], p, joint_pos_lower[joint], joint_pos_upper[joint] },
                );
                out_of_range += 1;
            }
        }
    }
    return out_of_range;
}

fn printRobotState(state: *const protocol.RobotData) void {
    const ax = state.imu.accX();
    const ay = state.imu.accY();
    const az = state.imu.accZ();
    const acc_norm = @sqrt(ax * ax + ay * ay + az * az);
    std.debug.print(
        "  tick={d} imu_ts={d} rpy=({d:.2}, {d:.2}, {d:.2}) deg |acc|={d:.3} m/s^2\n",
        .{
            state.tick,
            state.imu.timestamp,
            state.imu.angleRoll(),
            state.imu.anglePitch(),
            state.imu.angleYaw(),
            acc_norm,
        },
    );
    for (0..4) |leg| {
        std.debug.print("  {s}:", .{leg_names[leg]});
        for (0..3) |joint| {
            const j = state.joint_data.joint_data[leg * 3 + joint];
            std.debug.print(
                " {s}[p={d:.3} v={d:.3} t={d:.2} T={d:.0}]",
                .{ joint_names[joint], j.position, j.velocity, j.torque, j.temperature },
            );
        }
        std.debug.print("\n", .{});
    }
}

fn waitForHealthyTelemetry(receiver: *sdk.Receiver) !protocol.RobotData {
    g_rx_count.store(0, .release);
    g_last_rx_ns.store(0, .release);

    std.debug.print("Pre-flight: waiting for 0x0906 telemetry on UDP :43897...\n", .{});
    var waited_ms: usize = 0;
    while (waited_ms < 2000) : (waited_ms += 20) {
        if (g_stop_requested.load(.acquire)) return error.Aborted;
        if (g_rx_count.load(.acquire) >= 50) break;
        sleepMs(20);
    }

    const count = g_rx_count.load(.acquire);
    if (count < 50) {
        std.debug.print("FAIL: received only {d} 0x0906 packets in 2 s (check network.toml)\n", .{count});
        return error.NoTelemetry;
    }

    const s0 = receiver.getState();
    sleepMs(50);
    const s1 = receiver.getState();

    try checkStateFinite(&s1);
    if (s1.tick == s0.tick) {
        std.debug.print("FAIL: RobotData.tick did not advance ({d} -> {d})\n", .{ s0.tick, s1.tick });
        return error.StaleTelemetry;
    }

    const ax = s1.imu.accX();
    const ay = s1.imu.accY();
    const az = s1.imu.accZ();
    const acc_norm = @sqrt(ax * ax + ay * ay + az * az);
    if (acc_norm < 7.0 or acc_norm > 12.5) {
        std.debug.print("FAIL: abnormal IMU |acc| = {d:.3} m/s^2 (expected ~9.81)\n", .{acc_norm});
        return error.AbnormalImu;
    }

    std.debug.print("Pre-flight OK (rx_count={d}, tick {d}->{d}, |acc|={d:.3} m/s^2)\n", .{
        g_rx_count.load(.acquire),
        s0.tick,
        s1.tick,
        acc_norm,
    });
    printRobotState(&s1);
    return s1;
}

fn validateCommand(cmd: *const protocol.RobotCmd, limits: SafetyLimits) !void {
    for (cmd.joint_cmd, 0..) |j, idx| {
        if (!std.math.isFinite(j.position) or
            !std.math.isFinite(j.velocity) or
            !std.math.isFinite(j.torque) or
            !std.math.isFinite(j.kp) or
            !std.math.isFinite(j.kd))
        {
            std.debug.print("SAFETY ABORT: non-finite command on joint {d}\n", .{idx});
            return error.UnsafeCommand;
        }
        if (j.kp < 0 or j.kp > limits.max_cmd_kp or
            j.kd < 0 or j.kd > limits.max_cmd_kd or
            @abs(j.torque) > limits.max_cmd_torque)
        {
            std.debug.print(
                "SAFETY ABORT: command gain/torque out of bounds on joint {d} (kp={d:.2} kd={d:.2} tor={d:.2})\n",
                .{ idx, j.kp, j.kd, j.torque },
            );
            return error.UnsafeCommand;
        }
    }
}

fn checkRuntimeSafety(
    state: *const protocol.RobotData,
    cmd: ?*const protocol.RobotCmd,
    limits: SafetyLimits,
) !void {
    try checkStateFinite(state);

    const now = monotonicNs();
    const last_rx = g_last_rx_ns.load(.acquire);
    if (last_rx == 0 or (now > last_rx and (now - last_rx) > limits.max_rx_stale_ms * std.time.ns_per_ms)) {
        std.debug.print("SAFETY ABORT: telemetry timeout (> {d} ms)\n", .{limits.max_rx_stale_ms});
        return error.TelemetryTimeout;
    }

    for (state.joint_data.joint_data, 0..) |j, idx| {
        if (@abs(j.velocity) > limits.max_joint_vel) {
            std.debug.print("SAFETY ABORT: joint {d} velocity {d:.2} > {d:.2} rad/s\n", .{
                idx, j.velocity, limits.max_joint_vel,
            });
            return error.VelocityLimit;
        }
        if (@abs(j.torque) > limits.max_joint_torque_obs) {
            std.debug.print("SAFETY ABORT: joint {d} torque {d:.2} > {d:.2} Nm\n", .{
                idx, j.torque, limits.max_joint_torque_obs,
            });
            return error.TorqueLimit;
        }
        if (j.temperature > limits.max_joint_temp) {
            std.debug.print("SAFETY ABORT: joint {d} temperature {d:.1} > {d:.1} C\n", .{
                idx, j.temperature, limits.max_joint_temp,
            });
            return error.OverTemperature;
        }
        if (limits.max_track_error) |max_err| {
            if (cmd) |c| {
                if (c.joint_cmd[idx].kp > 0) {
                    const err = @abs(c.joint_cmd[idx].position - j.position);
                    if (err > max_err) {
                        std.debug.print("SAFETY ABORT: joint {d} tracking error {d:.3} > {d:.3} rad\n", .{
                            idx, err, max_err,
                        });
                        return error.TrackingError;
                    }
                }
            }
        }
    }
}

fn safeRelease(sender: *sdk.Sender) void {
    std.debug.print("Releasing control -> controlGet(.robot) [damping kd=5.0 for 2 s, then 0x113]...\n", .{});
    sender.controlGet(.robot);
    std.debug.print("Control released to onboard controller.\n", .{});
}

/// Smoothly moves the robot from its current calibrated pose to the folded
/// pre-homing pose before `0x31010c05`, so homing never swings the joints fast
/// when the starting pose is far away. Ends by releasing control to the robot
/// (`controlGet(.robot)`), ready for `allJointBackZero()`.
fn gentlePreHomingRamp(
    sender: *sdk.Sender,
    receiver: *sdk.Receiver,
    timer: *sdk.Timer,
) !void {
    const start = receiver.getState();
    var max_delta: f32 = 0;
    for (0..12) |i| {
        max_delta = @max(max_delta, @abs(pre_homing_pose[i] - start.joint_data.joint_data[i].position));
    }
    if (max_delta < 0.05) {
        std.debug.print("Pre-homing: already folded (max |dq|={d:.3} rad), skipping ramp.\n", .{max_delta});
        return;
    }

    // Cubic trajectory with zero end velocities: peak speed = 1.5 * delta / duration.
    const duration = @max(0.8, 1.5 * max_delta / pre_homing_max_speed);
    const ramp_ticks: usize = @intFromFloat(@ceil(duration * 1000.0));
    const hold_ticks: usize = 300;

    const limits = SafetyLimits{
        .max_cmd_kp = 65.0,
        .max_cmd_kd = 3.0,
        .max_cmd_torque = 0.0,
        .max_joint_vel = 8.0,
        .max_joint_torque_obs = 20.0,
        .max_track_error = 0.75,
    };

    std.debug.print(
        "Pre-homing safe ramp: max |dq|={d:.3} rad over {d:.1} s (peak speed <= {d:.2} rad/s, kp=60 kd=2.0)\n",
        .{ max_delta, duration, pre_homing_max_speed },
    );

    var start_pos: [12]f32 = undefined;
    var start_vel: [12]f32 = undefined;
    for (0..12) |i| {
        start_pos[i] = start.joint_data.joint_data[i].position;
        start_vel[i] = 0.0;
    }

    sender.controlGet(.sdk);
    errdefer safeRelease(sender);

    var max_err: f32 = 0;
    var max_vel_obs: f32 = 0;
    var max_tor: f32 = 0;

    for (0..ramp_ticks + hold_ticks) |tick| {
        if (g_stop_requested.load(.acquire)) return error.Aborted;
        timer.wait();
        const st = receiver.getState();
        if (@abs(st.imu.angleRoll()) > 30.0 or @abs(st.imu.anglePitch()) > 45.0) {
            std.debug.print(
                "POSTURE GUARD during pre-homing ramp: rpy=({d:.1}, {d:.1}) deg -> aborting to damping\n",
                .{ st.imu.angleRoll(), st.imu.anglePitch() },
            );
            return error.PostureUnsafe;
        }

        const elapsed: f32 = @as(f32, @floatFromInt(tick)) * 0.001;
        var cmd = std.mem.zeroes(protocol.RobotCmd);
        for (0..12) |i| {
            const pos = if (tick < ramp_ticks)
                cubicPosF32(start_pos[i], start_vel[i], pre_homing_pose[i], 0.0, elapsed, duration)
            else
                pre_homing_pose[i];
            const vel = if (tick < ramp_ticks)
                cubicVelF32(start_pos[i], start_vel[i], pre_homing_pose[i], 0.0, elapsed, duration)
            else
                0.0;
            cmd.joint_cmd[i] = .{
                .position = pos,
                .velocity = vel,
                .torque = 0.0,
                .kp = 60.0,
                .kd = 2.0,
            };
        }
        try validateCommand(&cmd, limits);
        try checkRuntimeSafety(&st, &cmd, limits);
        sender.sendCmd(&cmd);

        for (0..12) |i| {
            max_err = @max(max_err, @abs(cmd.joint_cmd[i].position - st.joint_data.joint_data[i].position));
            max_vel_obs = @max(max_vel_obs, @abs(st.joint_data.joint_data[i].velocity));
            max_tor = @max(max_tor, @abs(st.joint_data.joint_data[i].torque));
        }
    }

    std.debug.print(
        "Pre-homing ramp done: max track err={d:.3} rad, max |vel|={d:.3} rad/s, max |tor|={d:.3} Nm\n",
        .{ max_err, max_vel_obs, max_tor },
    );

    // Hand control back to the robot without the 2 s damping phase of
    // `controlGet(.robot)`: the legs already rest against the folded stops, and
    // damping would delay the robot's readiness for `0x31010c05`.
    sender.setCmd(protocol.cmd_release_control, 0);
    std.debug.print("Control released to onboard controller (0x113).\n", .{});
    sleepMs(100);
}

fn verifyFoldedHome(state: *const protocol.RobotData) !void {
    var max_err: f32 = 0;
    for (0..12) |i| {
        max_err = @max(max_err, @abs(state.joint_data.joint_data[i].position - pre_homing_pose[i]));
    }
    if (max_err > 0.3) {
        std.debug.print(
            "FAIL homing: pose not at folded home (max |q - home|={d:.3} rad); homing was incomplete\n",
            .{max_err},
        );
        printRobotState(state);
        return error.HomingIncomplete;
    }
}

/// Monitors `0x31010c05` homing telemetry at 10 Hz and prints progress.
fn monitorHoming(
    receiver: *sdk.Receiver,
    duration_s: f64,
    before: *const protocol.RobotData,
) !f32 {
    var timer = try sdk.Timer.init(100);
    const steps: usize = @intFromFloat(@max(10.0, duration_s * 10.0));
    var max_delta: f32 = 0;

    for (0..steps) |step| {
        if (g_stop_requested.load(.acquire)) return error.Aborted;
        timer.wait();
        const st = receiver.getState();
        try checkStateFinite(&st);
        for (0..12) |i| {
            max_delta = @max(max_delta, @abs(st.joint_data.joint_data[i].position - before.joint_data.joint_data[i].position));
        }
        if ((step + 1) % 10 == 0) {
            std.debug.print("  t={d:.1}s tick={d} max |dq|={d:.3} rad FL=({d:.3},{d:.3},{d:.3})\n", .{
                @as(f64, @floatFromInt(step + 1)) * 0.1,
                st.tick,
                max_delta,
                st.joint_data.flLeg()[0].position,
                st.joint_data.flLeg()[1].position,
                st.joint_data.flLeg()[2].position,
            });
        }
    }
    return max_delta;
}

// ---------------------------------------------------------------------------
// Stage 0: Read-only passive telemetry reception check
// ---------------------------------------------------------------------------
fn runStage0(cfg: Config) !void {
    const duration_s = cfg.duration_s orelse 2.0;
    std.debug.print("=== Stage 0: rx-passive (READ-ONLY, {d:.1} s, 0 packets sent) ===\n", .{duration_s});

    var receiver = try sdk.Receiver.init();
    defer receiver.deinit();
    receiver.registerCallback(onStatePacket, null);
    try receiver.start();

    const first = try waitForHealthyTelemetry(&receiver);
    const start_count = g_rx_count.load(.acquire);
    const start_ns = monotonicNs();

    var timer = try sdk.Timer.init(10);
    const steps: usize = @intFromFloat(@max(1.0, duration_s * 100.0));
    var prev_tick = first.tick;
    var tick_regresses: usize = 0;
    var max_abs_vel: f32 = 0;
    var max_abs_tor: f32 = 0;

    for (0..steps) |_| {
        if (g_stop_requested.load(.acquire)) break;
        timer.wait();
        const st = receiver.getState();
        try checkStateFinite(&st);
        if (st.tick < prev_tick) tick_regresses += 1;
        prev_tick = st.tick;
        for (st.joint_data.joint_data) |j| {
            max_abs_vel = @max(max_abs_vel, @abs(j.velocity));
            max_abs_tor = @max(max_abs_tor, @abs(j.torque));
        }
    }

    const elapsed_s = @as(f64, @floatFromInt(monotonicNs() - start_ns)) / @as(f64, std.time.ns_per_s);
    const delta_pkts = g_rx_count.load(.acquire) - start_count;
    const hz = @as(f64, @floatFromInt(delta_pkts)) / elapsed_s;
    const last = receiver.getState();

    std.debug.print("Result: {d} packets in {d:.3} s ({d:.1} Hz), tick {d}->{d}, regresses={d}\n", .{
        delta_pkts, elapsed_s, hz, first.tick, last.tick, tick_regresses,
    });
    std.debug.print("Observed peaks: max |vel|={d:.3} rad/s, max |tor|={d:.3} Nm\n", .{
        max_abs_vel, max_abs_tor,
    });
    printRobotState(&last);
    const cal_warnings = checkJointLimits(&last);
    if (cal_warnings > 0) {
        std.debug.print(
            "NOTE: {d} joint(s) outside calibrated range — run `homing --arm` (or robotStateInit) before motion stages.\n",
            .{cal_warnings},
        );
    }

    if (hz < 800.0 or hz > 1200.0) {
        std.debug.print("WARN: unexpected 0x0906 rate ({d:.1} Hz, expected ~1000 Hz)\n", .{hz});
        return error.UnexpectedRate;
    }
    if (tick_regresses != 0) return error.NonMonotonicTick;
    try failIfAborted();
    std.debug.print("PASS stage0 (rx-passive)\n", .{});
}

// ---------------------------------------------------------------------------
// Stage 1: Read-only 1 kHz Timer jitter & stall recovery under live UDP load
// ---------------------------------------------------------------------------
fn runStage1() !void {
    std.debug.print("=== Stage 1: timer-jitter (READ-ONLY, 2000 ticks + 500 ms stall test) ===\n", .{});

    var receiver = try sdk.Receiver.init();
    defer receiver.deinit();
    receiver.registerCallback(onStatePacket, null);
    try receiver.start();
    _ = try waitForHealthyTelemetry(&receiver);

    var timer = try sdk.Timer.init(1);
    const n_ticks: usize = 2000;
    var periods_us: [n_ticks]u64 = undefined;

    var prev = monotonicNs();
    const t0 = timer.currentTime();
    for (0..n_ticks) |i| {
        if (g_stop_requested.load(.acquire)) return error.Aborted;
        timer.wait();
        const now = monotonicNs();
        periods_us[i] = (now - prev) / 1000;
        prev = now;
        _ = receiver.getState(); // exercise the state lock under live 1 kHz writes
    }
    const elapsed = timer.intervalTime(t0);

    std.mem.sort(u64, &periods_us, {}, std.sort.asc(u64));
    const p50 = periods_us[n_ticks / 2];
    const p99 = periods_us[(n_ticks * 99) / 100];
    const max_us = periods_us[n_ticks - 1];
    std.debug.print(
        "1 kHz pacing: {d} ticks in {d:.4} s | period us: min={d} p50={d} p99={d} max={d}\n",
        .{ n_ticks, elapsed, periods_us[0], p50, p99, max_us },
    );

    // Stall recovery check (simulates 7 s robotStateInit without bursting).
    var stall_timer = try sdk.Timer.init(1);
    sleepMs(500);
    const stall_t0 = stall_timer.currentTime();
    for (0..250) |_| {
        if (g_stop_requested.load(.acquire)) return error.Aborted;
        stall_timer.wait();
    }
    const stall_elapsed = stall_timer.intervalTime(stall_t0);
    std.debug.print("Stall recovery: 250 ticks after 500 ms stall took {d:.4} s (expected ~0.249 s)\n", .{
        stall_elapsed,
    });

    if (elapsed < 1.9 or elapsed > 2.2) return error.BadPacing;
    if (stall_elapsed < 0.22 or stall_elapsed > 0.35) return error.CatchUpBurst;
    std.debug.print("PASS stage1 (timer-jitter)\n", .{});
}

// ---------------------------------------------------------------------------
// Stage 2: Armed zero-torque control authority & clean release test
// ---------------------------------------------------------------------------
fn runStage2(cfg: Config) !void {
    if (!cfg.arm) {
        std.debug.print("REFUSED: stage2 sends control commands to {s}:{d}. Pass --arm to confirm.\n", .{
            cfg.ip, cfg.port,
        });
        return error.ArmRequired;
    }

    const duration_s = cfg.duration_s orelse 2.0;
    const total_ticks: usize = @intFromFloat(@max(100.0, duration_s * 1000.0));
    std.debug.print("=== Stage 2: safe-zero-torque ({s}:{d}, {d:.1} s, kp=0 kd=0 tor=0) ===\n", .{
        cfg.ip, cfg.port, duration_s,
    });

    var receiver = try sdk.Receiver.init();
    defer receiver.deinit();
    receiver.registerCallback(onStatePacket, null);
    try receiver.start();
    _ = try waitForHealthyTelemetry(&receiver);

    var sender = try sdk.Sender.init(cfg.ip, cfg.port);
    defer sender.deinit();

    const limits = SafetyLimits{ .max_cmd_kp = 0.0, .max_cmd_kd = 0.0, .max_cmd_torque = 0.0 };
    const zero_cmd = std.mem.zeroes(protocol.RobotCmd);
    try validateCommand(&zero_cmd, limits);

    std.debug.print("Acquiring SDK control (0x114)... Press Ctrl-C anytime to abort safely.\n", .{});
    sender.controlGet(.sdk);
    defer safeRelease(&sender);

    var timer = try sdk.Timer.init(1);
    var sent: usize = 0;
    var max_vel: f32 = 0;
    var max_tor: f32 = 0;

    for (0..total_ticks) |_| {
        if (g_stop_requested.load(.acquire)) {
            std.debug.print("Signal received, stopping cleanly.\n", .{});
            break;
        }
        timer.wait();
        const state = receiver.getState();
        try checkRuntimeSafety(&state, &zero_cmd, limits);

        for (state.joint_data.joint_data) |j| {
            max_vel = @max(max_vel, @abs(j.velocity));
            max_tor = @max(max_tor, @abs(j.torque));
        }

        sender.sendCmd(&zero_cmd);
        sent += 1;
    }

    std.debug.print("Sent {d} zero-torque frames (max |vel|={d:.3} rad/s, max |tor|={d:.3} Nm)\n", .{
        sent, max_vel, max_tor,
    });
    try failIfAborted();
    std.debug.print("PASS stage2 (safe-zero-torque)\n", .{});
}

// ---------------------------------------------------------------------------
// Stage 3: Pure damping ramp (dissipative only) + optional watchdog test
// ---------------------------------------------------------------------------
fn runStage3(cfg: Config) !void {
    if (!cfg.arm) {
        std.debug.print("REFUSED: stage3 sends damping commands to {s}:{d}. Pass --arm to confirm.\n", .{
            cfg.ip, cfg.port,
        });
        return error.ArmRequired;
    }

    const duration_s = cfg.duration_s orelse 3.0;
    const total_ticks: usize = @intFromFloat(@max(500.0, duration_s * 1000.0));
    std.debug.print("=== Stage 3: safe-damping ({s}:{d}, {d:.1} s, kd ramp 0 -> 1.5 -> 0) ===\n", .{
        cfg.ip, cfg.port, duration_s,
    });

    var receiver = try sdk.Receiver.init();
    defer receiver.deinit();
    receiver.registerCallback(onStatePacket, null);
    try receiver.start();
    _ = try waitForHealthyTelemetry(&receiver);

    var sender = try sdk.Sender.init(cfg.ip, cfg.port);
    defer sender.deinit();

    const limits = SafetyLimits{ .max_cmd_kp = 0.0, .max_cmd_kd = 2.0, .max_cmd_torque = 0.0 };

    std.debug.print("Acquiring SDK control (0x114)...\n", .{});
    sender.controlGet(.sdk);
    defer safeRelease(&sender);

    var timer = try sdk.Timer.init(1);
    var max_vel: f32 = 0;
    var max_tor: f32 = 0;

    for (0..total_ticks) |tick| {
        if (g_stop_requested.load(.acquire)) break;
        timer.wait();

        const phase = @as(f32, @floatFromInt(tick)) / @as(f32, @floatFromInt(total_ticks));
        const kd: f32 = if (phase < 0.25)
            1.5 * (phase / 0.25)
        else if (phase < 0.75)
            1.5
        else
            1.5 * ((1.0 - phase) / 0.25);

        var cmd = std.mem.zeroes(protocol.RobotCmd);
        for (&cmd.joint_cmd) |*j| j.kd = kd;
        try validateCommand(&cmd, limits);

        const state = receiver.getState();
        try checkRuntimeSafety(&state, &cmd, limits);

        for (state.joint_data.joint_data) |j| {
            max_vel = @max(max_vel, @abs(j.velocity));
            max_tor = @max(max_tor, @abs(j.torque));
        }

        sender.sendCmd(&cmd);
    }

    if (cfg.test_timeout and !g_stop_requested.load(.acquire)) {
        std.debug.print("Testing onboard >1 s SDK timeout watchdog (pausing sendCmd for 1.5 s)...\n", .{});
        sleepMs(1500);
        const after = receiver.getState();
        try checkRuntimeSafety(&after, null, limits);
        std.debug.print("Onboard watchdog window completed safely (tick={d}).\n", .{after.tick});
    }

    std.debug.print("Stage 3 telemetry peaks: max |vel|={d:.3} rad/s, max |tor|={d:.3} Nm\n", .{
        max_vel, max_tor,
    });
    try failIfAborted();
    std.debug.print("PASS stage3 (safe-damping)\n", .{});
}

// ---------------------------------------------------------------------------
// Stage 4: Soft PD hold at current measured pose (zero target displacement)
// ---------------------------------------------------------------------------
fn runStage4(cfg: Config) !void {
    if (!cfg.arm) {
        std.debug.print("REFUSED: stage4 sends PD hold commands to {s}:{d}. Pass --arm to confirm.\n", .{
            cfg.ip, cfg.port,
        });
        return error.ArmRequired;
    }

    const duration_s = cfg.duration_s orelse 3.0;
    const target_kp: f32 = cfg.kp orelse 15.0;
    const total_ticks: usize = @intFromFloat(@max(500.0, duration_s * 1000.0));
    std.debug.print("=== Stage 4: safe-hold-pose ({s}:{d}, {d:.1} s, kp 0->{d:.1}->0, kd=0.7) ===\n", .{
        cfg.ip, cfg.port, duration_s, target_kp,
    });

    var receiver = try sdk.Receiver.init();
    defer receiver.deinit();
    receiver.registerCallback(onStatePacket, null);
    try receiver.start();
    const initial = try waitForHealthyTelemetry(&receiver);
    if (checkJointLimits(&initial) > 0) {
        std.debug.print("REFUSED: joints outside calibrated range; run `homing --arm` (0x31010c05) first.\n", .{});
        return error.UncalibratedJoints;
    }

    var sender = try sdk.Sender.init(cfg.ip, cfg.port);
    defer sender.deinit();

    const limits = SafetyLimits{
        .max_cmd_kp = target_kp + 0.1,
        .max_cmd_kd = 1.0,
        .max_cmd_torque = 0.0,
        .max_track_error = 0.5,
    };

    std.debug.print("Acquiring SDK control (0x114) and holding current measured joint angles...\n", .{});
    sender.controlGet(.sdk);
    defer safeRelease(&sender);

    var timer = try sdk.Timer.init(1);
    var max_err: f32 = 0;
    var max_tor: f32 = 0;

    for (0..total_ticks) |tick| {
        if (g_stop_requested.load(.acquire)) break;
        timer.wait();

        const phase = @as(f32, @floatFromInt(tick)) / @as(f32, @floatFromInt(total_ticks));
        const kp: f32 = if (phase < 0.25)
            target_kp * (phase / 0.25)
        else if (phase < 0.75)
            target_kp
        else
            target_kp * ((1.0 - phase) / 0.25);

        var cmd = std.mem.zeroes(protocol.RobotCmd);
        for (0..12) |i| {
            cmd.joint_cmd[i] = .{
                .position = initial.joint_data.joint_data[i].position,
                .velocity = 0,
                .torque = 0,
                .kp = kp,
                .kd = 0.7,
            };
        }
        try validateCommand(&cmd, limits);

        const state = receiver.getState();
        try checkRuntimeSafety(&state, &cmd, limits);

        for (0..12) |i| {
            max_err = @max(max_err, @abs(cmd.joint_cmd[i].position - state.joint_data.joint_data[i].position));
            max_tor = @max(max_tor, @abs(state.joint_data.joint_data[i].torque));
        }
        sender.sendCmd(&cmd);
    }

    std.debug.print("Stage 4 summary: max |q_goal - q_real|={d:.4} rad, max |tor|={d:.3} Nm\n", .{
        max_err, max_tor,
    });
    try failIfAborted();
    std.debug.print("PASS stage4 (safe-hold-pose)\n", .{});
}

// ---------------------------------------------------------------------------
// Homing: Standalone AllJointBackZero (0x31010c05) startup calibration check
// ---------------------------------------------------------------------------
fn runHoming(cfg: Config) !void {
    if (!cfg.arm) {
        std.debug.print(
            "REFUSED: homing sends 0x31010c05 (AllJointBackZero) to {s}:{d}.\n" ++
                "Place the robot in the crouched ready pose (or suspended) and pass --arm.\n",
            .{ cfg.ip, cfg.port },
        );
        return error.ArmRequired;
    }

    const duration_s = cfg.duration_s orelse 7.5;
    std.debug.print("=== Homing: AllJointBackZero (0x31010c05 -> {s}:{d}, monitor {d:.1} s) ===\n", .{
        cfg.ip, cfg.port, duration_s,
    });

    var receiver = try sdk.Receiver.init();
    defer receiver.deinit();
    receiver.registerCallback(onStatePacket, null);
    try receiver.start();
    const before = try waitForHealthyTelemetry(&receiver);

    var sender = try sdk.Sender.init(cfg.ip, cfg.port);
    defer sender.deinit();

    var timer = try sdk.Timer.init(1);
    if (checkJointLimits(&before) == 0) {
        try gentlePreHomingRamp(&sender, &receiver, &timer);
    } else {
        std.debug.print("Pre-homing: joints outside calibrated range; skipping ramp (encoder readings unreliable)\n", .{});
    }

    std.debug.print("Sending AllJointBackZero (0x31010c05)...\n", .{});
    sender.allJointBackZero();
    const homing_start = receiver.getState();
    const max_delta = try monitorHoming(&receiver, duration_s, &homing_start);

    const after = receiver.getState();
    std.debug.print("Post-homing state:\n", .{});
    printRobotState(&after);
    const remaining = checkJointLimits(&after);
    if (remaining > 0) {
        std.debug.print("FAIL homing: {d} joint(s) still outside calibrated range.\n", .{remaining});
        return error.HomingIncomplete;
    }
    try verifyFoldedHome(&after);
    try failIfAborted();
    std.debug.print("PASS homing (all 12 joints calibrated, max observed delta={d:.3} rad)\n", .{max_delta});
}

fn cubicPosF32(x0: f32, v0: f32, xf: f32, vf: f32, t: f32, duration: f32) f32 {
    if (duration <= 0.0 or t >= duration) return xf;
    if (t <= 0.0) return x0;
    const d2 = duration * duration;
    const d3 = d2 * duration;
    const t2 = t * t;
    const t3 = t2 * t;
    const a = (vf * duration - 2.0 * xf + v0 * duration + 2.0 * x0) / d3;
    const b = (3.0 * xf - vf * duration - 2.0 * v0 * duration - 3.0 * x0) / d2;
    return a * t3 + b * t2 + v0 * t + x0;
}

fn cubicVelF32(x0: f32, v0: f32, xf: f32, vf: f32, t: f32, duration: f32) f32 {
    if (duration <= 0.0 or t >= duration) return vf;
    if (t <= 0.0) return v0;
    const d2 = duration * duration;
    const d3 = d2 * duration;
    const t2 = t * t;
    const a = (vf * duration - 2.0 * xf + v0 * duration + 2.0 * x0) / d3;
    const b = (3.0 * xf - vf * duration - 2.0 * v0 * duration - 3.0 * x0) / d2;
    return 3.0 * a * t2 + 2.0 * b * t + v0;
}

fn preStandIkJoints() [12]f32 {
    // Exact two-link IK from Lite3_rl_deploy/src/math.zig (pre_height=0.12, l1=0.20, l2=0.21).
    const l1: f32 = 0.20;
    const l2: f32 = 0.21;
    const h: f32 = 0.12;
    const hip_cos = std.math.clamp((l1 * l1 + h * h - l2 * l2) / (2.0 * h * l1), -1.0, 1.0);
    const knee_cos = std.math.clamp((l1 * l1 + l2 * l2 - h * h) / (2.0 * l1 * l2), -1.0, 1.0);
    const hip_y = std.math.clamp(-std.math.acos(hip_cos), joint_pos_lower[1], joint_pos_upper[1]);
    const knee = std.math.clamp(std.math.pi - std.math.acos(knee_cos), joint_pos_lower[2], joint_pos_upper[2]);
    return .{
        0.0, hip_y, knee,
        0.0, hip_y, knee,
        0.0, hip_y, knee,
        0.0, hip_y, knee,
    };
}

// ---------------------------------------------------------------------------
// Stage 5: Full Lite3_rl_deploy cycle:
//   homing (robotStateInit) -> idle -> stand (0, -0.8, 1.6) -> hold -> damping lie-down -> release
// ---------------------------------------------------------------------------
fn runStandCycle(cfg: Config) !void {
    if (!cfg.arm) {
        std.debug.print(
            "REFUSED: stage5 (stand-cycle) stands the robot up and lies down in damping.\n" ++
                "Pass --arm to confirm the area is clear.\n",
            .{},
        );
        return error.ArmRequired;
    }

    const hold_s = cfg.duration_s orelse 2.5;
    std.debug.print(
        "=== Stage 5: stand-cycle ({s}:{d}) ===\n" ++
            "  Flow: robotStateInit (homing ~7 s) -> Idle (1.5 s) -> StandUp (3.0 s to [0,-0.8,1.6], kp=100 kd=2.5)\n" ++
            "        -> Hold ({d:.1} s) -> JointDamping (3.0 s, kp=0 kd=2.5) -> controlGet(.robot)\n",
        .{ cfg.ip, cfg.port, hold_s },
    );

    var receiver = try sdk.Receiver.init();
    defer receiver.deinit();
    receiver.registerCallback(onStatePacket, null);
    try receiver.start();
    _ = try waitForHealthyTelemetry(&receiver);

    var sender = try sdk.Sender.init(cfg.ip, cfg.port);
    defer sender.deinit();

    // 1. Smooth pre-homing ramp (when calibrated), then homing calibration + acquire SDK control
    //    (same end state as Lite3_rl_deploy HardwareInterface.init/start).
    std.debug.print("[1/5] Homing: pre-ramp (calibrated) -> AllJointBackZero (0x31010c05) + 7 s -> 0x114 x2...\n", .{});
    var timer = try sdk.Timer.init(1);

    const limits = SafetyLimits{
        .max_cmd_kp = 105.0,
        .max_cmd_kd = 3.0,
        .max_cmd_torque = 0.0,
        .max_joint_vel = 15.0,
        .max_joint_torque_obs = 35.0,
    };

    const initial_state = receiver.getState();
    const initial_cal = checkJointLimits(&initial_state);
    if (initial_cal == 0) {
        try gentlePreHomingRamp(&sender, &receiver, &timer);
    } else {
        std.debug.print("Pre-homing: {d} joint(s) outside calibrated range; skipping ramp\n", .{initial_cal});
    }

    sender.allJointBackZero();
    const homing_start = receiver.getState();
    _ = try monitorHoming(&receiver, 7.0, &homing_start);
    const homed_state = receiver.getState();
    try verifyFoldedHome(&homed_state);

    sender.controlGet(.sdk);
    sender.controlGet(.sdk);
    defer safeRelease(&sender);

    const zero_cmd = std.mem.zeroes(protocol.RobotCmd);

    // 2. Idle phase (1.5 s): keep streaming zeroCommand at 1 kHz, confirm joints calibrated.
    std.debug.print("[2/5] Idle settle (1.5 s, zero torque at 1 kHz)...\n", .{});
    for (0..1500) |_| {
        if (g_stop_requested.load(.acquire)) break;
        timer.wait();
        const st = receiver.getState();
        try checkRuntimeSafety(&st, null, limits);
        sender.sendCmd(&zero_cmd);
    }

    const stand_start = receiver.getState();
    printRobotState(&stand_start);
    if (checkJointLimits(&stand_start) > 0) {
        std.debug.print("SAFETY ABORT: joints still outside calibrated limits after homing!\n", .{});
        return error.UncalibratedJoints;
    }

    // 3. StandUp + Hold using exact Lite3_rl_deploy trajectory:
    //    0..1.5s: start -> pre-stand IK (0, -1.355, 2.550)
    //    1.5..3.0s: pre-stand IK -> default standing pose (0, -0.8, 1.6)
    //    3.0..(3.0+hold_s): hold (0, -0.8, 1.6)
    const pre_goal = preStandIkJoints();
    const stand_final = [12]f32{
        0.0, -0.8, 1.6,
        0.0, -0.8, 1.6,
        0.0, -0.8, 1.6,
        0.0, -0.8, 1.6,
    };
    const stage_dur: f32 = 1.5;
    const total_stand_ticks: usize = @intFromFloat((3.0 + hold_s) * 1000.0);

    var start_pos: [12]f32 = undefined;
    var start_vel: [12]f32 = undefined;
    for (0..12) |i| {
        start_pos[i] = stand_start.joint_data.joint_data[i].position;
        start_vel[i] = stand_start.joint_data.joint_data[i].velocity;
    }

    std.debug.print(
        "[3/5] Standing up -> pre-IK ({d:.3}, {d:.3}) -> default stand (0.0, -0.8, 1.6) + hold {d:.1} s...\n",
        .{ pre_goal[1], pre_goal[2], hold_s },
    );

    var max_tor_stand: f32 = 0;
    var max_err_hold: f32 = 0;
    var tripped_early = false;

    for (0..total_stand_ticks) |tick| {
        if (g_stop_requested.load(.acquire)) {
            std.debug.print("Signal received during StandUp/Hold -> switching to damping.\n", .{});
            tripped_early = true;
            break;
        }
        timer.wait();

        const st = receiver.getState();
        // Posture guard matching Lite3_rl_deploy/src/safety.zig (30 deg roll, 45 deg pitch).
        if (@abs(st.imu.angleRoll()) > 30.0 or @abs(st.imu.anglePitch()) > 45.0) {
            std.debug.print("POSTURE GUARD: rpy=({d:.1}, {d:.1}) deg -> switching to damping!\n", .{
                st.imu.angleRoll(), st.imu.anglePitch(),
            });
            tripped_early = true;
            break;
        }
        checkRuntimeSafety(&st, null, limits) catch |err| {
            std.debug.print("Safety trip ({s}) during StandUp/Hold -> switching to damping.\n", .{@errorName(err)});
            tripped_early = true;
            break;
        };

        const elapsed: f32 = @as(f32, @floatFromInt(tick)) * 0.001;
        var cmd = std.mem.zeroes(protocol.RobotCmd);
        for (0..12) |i| {
            const pos = if (elapsed <= stage_dur)
                cubicPosF32(start_pos[i], start_vel[i], pre_goal[i], 0.0, elapsed, stage_dur)
            else
                cubicPosF32(pre_goal[i], 0.0, stand_final[i], 0.0, elapsed - stage_dur, stage_dur);
            const vel = if (elapsed <= stage_dur)
                cubicVelF32(start_pos[i], start_vel[i], pre_goal[i], 0.0, elapsed, stage_dur)
            else
                cubicVelF32(pre_goal[i], 0.0, stand_final[i], 0.0, elapsed - stage_dur, stage_dur);
            cmd.joint_cmd[i] = .{
                .position = pos,
                .velocity = vel,
                .torque = 0.0,
                .kp = 100.0,
                .kd = 2.5,
            };
        }
        try validateCommand(&cmd, limits);
        sender.sendCmd(&cmd);

        for (0..12) |i| {
            max_tor_stand = @max(max_tor_stand, @abs(st.joint_data.joint_data[i].torque));
            if (tick >= 3000) {
                max_err_hold = @max(max_err_hold, @abs(stand_final[i] - st.joint_data.joint_data[i].position));
            }
        }

        if (tick == 750 or tick == 1500 or tick == 2250 or tick == 3000 or tick == total_stand_ticks - 1) {
            std.debug.print(
                "  t={d:.2}s rpy=({d:.1},{d:.1}) FL=({d:.3},{d:.3},{d:.3}) HR=({d:.3},{d:.3},{d:.3}) max|tau|={d:.2}Nm\n",
                .{
                    elapsed,
                    st.imu.angleRoll(),
                    st.imu.anglePitch(),
                    st.joint_data.flLeg()[0].position,
                    st.joint_data.flLeg()[1].position,
                    st.joint_data.flLeg()[2].position,
                    st.joint_data.hrLeg()[0].position,
                    st.joint_data.hrLeg()[1].position,
                    st.joint_data.hrLeg()[2].position,
                    max_tor_stand,
                },
            );
        }
    }

    // 4. Controlled JointDamping lie-down (kp=0, kd=2.5 for 3.0 s, matching Lite3_rl_deploy).
    std.debug.print("[4/5] Switching to JointDamping (kp=0, kd=2.5 for 3.0 s) to lie down smoothly...\n", .{});
    var damp_cmd = std.mem.zeroes(protocol.RobotCmd);
    for (&damp_cmd.joint_cmd) |*j| j.kd = 2.5;

    var max_damp_vel: f32 = 0;
    var max_damp_tor: f32 = 0;
    for (0..3000) |tick| {
        timer.wait();
        const st = receiver.getState();
        sender.sendCmd(&damp_cmd);
        for (st.joint_data.joint_data) |j| {
            max_damp_vel = @max(max_damp_vel, @abs(j.velocity));
            max_damp_tor = @max(max_damp_tor, @abs(j.torque));
        }
        if (tick == 500 or tick == 1500 or tick == 2999) {
            std.debug.print(
                "  damp t={d:.2}s rpy=({d:.1},{d:.1}) FL=({d:.3},{d:.3},{d:.3}) max|v|={d:.2} max|tau|={d:.2}Nm\n",
                .{
                    @as(f32, @floatFromInt(tick)) * 0.001,
                    st.imu.angleRoll(),
                    st.imu.anglePitch(),
                    st.joint_data.flLeg()[0].position,
                    st.joint_data.flLeg()[1].position,
                    st.joint_data.flLeg()[2].position,
                    max_damp_vel,
                    max_damp_tor,
                },
            );
        }
    }

    std.debug.print("[5/5] Summary: stand max|tau|={d:.2} Nm, hold max|err|={d:.4} rad, damp max|v|={d:.2} rad/s\n", .{
        max_tor_stand, max_err_hold, max_damp_vel,
    });
    const final_state = receiver.getState();
    printRobotState(&final_state);
    if (tripped_early) return error.Aborted;
    try failIfAborted();
    std.debug.print("PASS stage5 (stand-cycle)\n", .{});
}

// ---------------------------------------------------------------------------
// Single-joint small cubicSpline nudge (SUSPENDED robot required)
// ---------------------------------------------------------------------------
fn runSingleJoint(cfg: Config) !void {
    if (!cfg.arm or !cfg.suspended) {
        std.debug.print(
            "REFUSED: single-joint moves a joint on {s}:{d}. Robot MUST be suspended.\n" ++
                "Pass BOTH --arm and --suspended to confirm.\n",
            .{ cfg.ip, cfg.port },
        );
        return error.SuspendedRequired;
    }

    const target_idx = cfg.leg * 3 + cfg.joint;
    const kp: f32 = cfg.kp orelse 25.0;
    std.debug.print(
        "=== Single-joint ({s} {s}, amp={d:.3} rad, kp={d:.1}, kd=0.7) ===\n",
        .{ leg_names[cfg.leg], joint_names[cfg.joint], cfg.amp_rad, kp },
    );

    var receiver = try sdk.Receiver.init();
    defer receiver.deinit();
    receiver.registerCallback(onStatePacket, null);
    try receiver.start();
    const initial = try waitForHealthyTelemetry(&receiver);
    if (checkJointLimits(&initial) > 0) {
        std.debug.print("REFUSED: joints outside calibrated range; run `homing --arm` (0x31010c05) first.\n", .{});
        return error.UncalibratedJoints;
    }

    var sender = try sdk.Sender.init(cfg.ip, cfg.port);
    defer sender.deinit();

    const limits = SafetyLimits{
        .max_cmd_kp = kp + 0.1,
        .max_cmd_kd = 1.0,
        .max_cmd_torque = 0.0,
        .max_joint_torque_obs = 20.0,
        .max_track_error = 0.5,
    };

    const q0: f64 = initial.joint_data.joint_data[target_idx].position;
    const lower: f64 = joint_pos_lower[cfg.joint];
    const upper: f64 = joint_pos_upper[cfg.joint];
    // Move toward the farther joint limit, then clip the target into the limits.
    const dir: f64 = if (upper - q0 >= q0 - lower) 1.0 else -1.0;
    const q1: f64 = std.math.clamp(q0 + dir * cfg.amp_rad, lower, upper);
    const amp = @abs(q1 - q0);
    std.debug.print("Target trajectory: {d:.3} -> {d:.3} -> {d:.3} rad over 2.0 s\n", .{ q0, q1, q0 });

    sender.controlGet(.sdk);
    defer safeRelease(&sender);

    var timer = try sdk.Timer.init(1);
    const half_ticks: usize = 1000; // 1.0 s out, 1.0 s back
    var max_track_err: f32 = 0;
    var observed_excursion: f64 = 0;

    for (0..(half_ticks * 2)) |tick| {
        if (g_stop_requested.load(.acquire)) break;
        timer.wait();

        const going_out = tick < half_ticks;
        const local_t: f64 = @as(f64, @floatFromInt(if (going_out) tick else tick - half_ticks)) * 0.001;
        const p_start = if (going_out) q0 else q1;
        const p_end = if (going_out) q1 else q0;

        var pos: f64 = undefined;
        var next: f64 = undefined;
        var next2: f64 = undefined;
        sdk.cubicSpline(p_start, 0, p_end, 0, local_t, 0.001, 1.0, &pos, &next, &next2);
        const vel = (next - pos) / 0.001;

        var cmd = std.mem.zeroes(protocol.RobotCmd);
        for (0..12) |i| {
            cmd.joint_cmd[i] = .{
                .position = initial.joint_data.joint_data[i].position,
                .velocity = 0,
                .torque = 0,
                .kp = @min(kp, 20.0),
                .kd = 0.7,
            };
        }
        cmd.joint_cmd[target_idx] = .{
            .position = @floatCast(pos),
            .velocity = @floatCast(vel),
            .torque = 0,
            .kp = kp,
            .kd = 0.7,
        };
        try validateCommand(&cmd, limits);

        const state = receiver.getState();
        try checkRuntimeSafety(&state, &cmd, limits);

        const real_pos = state.joint_data.joint_data[target_idx].position;
        max_track_err = @max(max_track_err, @abs(cmd.joint_cmd[target_idx].position - real_pos));
        observed_excursion = @max(observed_excursion, @abs(@as(f64, real_pos) - q0));

        sender.sendCmd(&cmd);
    }

    std.debug.print(
        "Single-joint summary: commanded amp={d:.3} rad, observed excursion={d:.3} rad, max track err={d:.4} rad\n",
        .{ amp, observed_excursion, max_track_err },
    );
    if (!g_stop_requested.load(.acquire) and observed_excursion < amp * 0.25) {
        std.debug.print("WARN: joint barely moved ({d:.3} rad) — check motor power / SDK control mode\n", .{
            observed_excursion,
        });
    }
    try failIfAborted();
    std.debug.print("PASS single-joint\n", .{});
}

// ---------------------------------------------------------------------------
// Stage 6: Full stand-up sequence (supports --dry-run without sending UDP)
// ---------------------------------------------------------------------------
fn runStage6(cfg: Config) !void {
    if (!cfg.dry_run and (!cfg.arm or !cfg.suspended)) {
        std.debug.print(
            "REFUSED: stage6 runs full 12-joint stand-up on {s}:{d}.\n" ++
                "Pass --dry-run (no UDP sent) OR BOTH --arm and --suspended.\n",
            .{ cfg.ip, cfg.port },
        );
        return error.SuspendedRequired;
    }

    std.debug.print("=== Stage 6: stand-up ({s}, {s}:{d}) ===\n", .{
        if (cfg.dry_run) "DRY-RUN (0 UDP sent)" else "ARMED + SUSPENDED",
        cfg.ip,
        cfg.port,
    });

    var receiver = try sdk.Receiver.init();
    defer receiver.deinit();
    receiver.registerCallback(onStatePacket, null);
    try receiver.start();
    _ = try waitForHealthyTelemetry(&receiver);

    var sender: ?sdk.Sender = null;
    if (!cfg.dry_run) {
        sender = try sdk.Sender.init(cfg.ip, cfg.port);
    }
    defer if (sender) |*s| s.deinit();

    const limits = SafetyLimits{
        .max_cmd_kp = 85.0,
        .max_cmd_kd = 1.0,
        .max_cmd_torque = 0.0,
        .max_joint_vel = 12.0,
        .max_joint_torque_obs = 25.0,
    };

    var timer = try sdk.Timer.init(1);
    if (sender) |*s| {
        std.debug.print("Calling robotStateInit() (zeros joints & acquires control, ~7 s)...\n", .{});
        s.robotStateInit();
    }
    defer if (sender) |*s| safeRelease(s);

    var cmd = std.mem.zeroes(protocol.RobotCmd);
    const start_time = timer.currentTime();
    var state = receiver.getState();
    const cal_warnings = checkJointLimits(&state);
    if (cal_warnings > 0 and !cfg.dry_run) {
        std.debug.print("SAFETY ABORT: {d} joint(s) still out of range after robotStateInit()!\n", .{cal_warnings});
        return error.UncalibratedJoints;
    }
    sdk.getInitData(state.joint_data, 0.0);

    // Dry-run runs 3.0 s (covers full 1.0 s preStandUp + 1.5 s standUp + 0.5 s hold).
    const max_ticks: i32 = if (cfg.dry_run) 3000 else 10000;
    var time_tick: i32 = 0;
    var validated_cmds: usize = 0;

    while (time_tick < max_ticks) {
        if (g_stop_requested.load(.acquire)) break;
        timer.wait();
        const now_time = timer.intervalTime(start_time);
        time_tick += 1;
        state = receiver.getState();

        if (time_tick < 1000) sdk.preStandUp(&cmd, now_time, &state);
        if (time_tick == 1000) sdk.getInitData(state.joint_data, now_time);
        if (time_tick >= 1000) sdk.standUp(&cmd, now_time, &state);

        try validateCommand(&cmd, limits);
        try checkRuntimeSafety(&state, null, limits);
        validated_cmds += 1;

        if (sender) |*s| {
            s.sendCmd(&cmd);
        }

        if (time_tick == 500 or time_tick == 1000 or time_tick == 2000 or time_tick == 3000) {
            std.debug.print(
                "  tick={d} t={d:.3}s FL_cmd=({d:.3},{d:.3},{d:.3}) kp={d:.0} kd={d:.1}\n",
                .{
                    time_tick,
                    now_time,
                    cmd.flLeg()[0].position,
                    cmd.flLeg()[1].position,
                    cmd.flLeg()[2].position,
                    cmd.flLeg()[0].kp,
                    cmd.flLeg()[0].kd,
                },
            );
        }
    }

    std.debug.print("Stage 6 completed ({d} ticks validated, elapsed {d:.3} s)\n", .{
        validated_cmds, timer.intervalTime(start_time),
    });
    try failIfAborted();
    std.debug.print("PASS stage6 ({s})\n", .{if (cfg.dry_run) "dry-run" else "stand-up"});
}

pub fn main(init: std.process.Init.Minimal) !void {
    installSignalHandlers();

    const cfg = (try parseArgs(init.args)) orelse return;
    switch (cfg.stage) {
        .stage0 => try runStage0(cfg),
        .stage1 => try runStage1(),
        .stage2 => try runStage2(cfg),
        .stage3 => try runStage3(cfg),
        .stage4 => try runStage4(cfg),
        .homing => try runHoming(cfg),
        .stage5 => try runStandCycle(cfg),
        .single_joint => try runSingleJoint(cfg),
        .stage6 => try runStage6(cfg),
    }
}
