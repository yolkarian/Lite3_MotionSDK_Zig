# Jueying Lite3 Motion SDK (official `.so`, Zig 0.17)

[简体中文](./README_ZH.md)

<img src="./img/testFlowEN.png"/>

Zig bindings to the official DeepRobotics Jueying Lite3 Motion SDK shared
library.

This branch links **only** the official
`libdeeprobotics_legged_sdk_{x86_64,aarch64}.so`. The old hand-written C ABI
wrapper (`libdeeprobotics_legged_wrapped_sdk_*.so`) is removed. The Zig side
calls the vendor C++ methods directly through their Itanium ABI symbol names;
no C++ compiler and no wrapper source are needed.

The sibling `pure-zig` branch goes one step further and removes the official
`.so` too, by implementing the UDP protocol directly in Zig.

> **Upstream status:** DeepRobotics now recommends
> [rl_training](https://github.com/DeepRoboticsLab/rl_training) and
> [Lite3_rl_deploy](https://github.com/DeepRoboticsLab/Lite3_rl_deploy).
> This repository remains a Zig binding for the legacy MotionSDK.

> **Safety notice:** Joint-level control can move the robot unexpectedly. Keep
> the robot suspended on a test stand, keep people at least 5 m away, verify
> communication first, and be ready to emergency-stop or stop `jy_exe` on the
> robot.

## 1 Current status

- Build system: Zig build system, tested with Zig `0.17.1`.
- Supported targets: `x86_64-linux-gnu` and `aarch64-linux-gnu`. The official
  library is glibc-based, so the target ABI must be `gnu`.
- Artifacts:
  - `zig-out/bin/Lite_motion_demo` — stand-up demo;
  - `zig-out/bin/lite3_loopback_test` — vendor-binding test, no robot required;
  - `zig-out/lib/libdeeprobotics_legged_sdk_<arch>.so` — the official library.
- Unit tests for the portable data types and motion helpers run on the build
  host with `zig build test`.
- No wrapper `.so`, no C/C++ sources, no `translate-c`, no Eigen.

## 2 MotionSDK control model

**MotionSDK** exposes five joint-level control parameters:

```text
pos_goal, vel_goal, kp, kd, torque_ff
```

When SDK sends joint commands to the robot, the underlying controller gives SDK
commands priority and distributes them to the 12 joints. The final joint command
is:

```text
T = kp * (pos_goal - pos_real) + kd * (vel_goal - vel_real) + torque_ff
```

The motor driver converts the final joint torque command into desired current
and performs closed-loop control at 20 kHz.

If the underlying controller does not receive SDK commands for more than about
1 second, it retrieves control, enters damping protection mode, and later clears
joint commands.

<img src="./img/MotionControlFlowEN.png"/>

Control parameter examples:

| Mode | Example |
| :-- | :-- |
| Position control | `pos_goal = 3.14, vel_goal = 0, kp = 30, kd = 0, torque_ff = 0` |
| Velocity control | `pos_goal = 0, vel_goal = 5, kp = 0, kd = 1, torque_ff = 0` |
| Damping control | `pos_goal = 0, vel_goal = 0, kp = 0, kd = 1, torque_ff = 0` |
| Torque control | `pos_goal = 0, vel_goal = 0, kp = 0, kd = 0, torque_ff = 3` |
| Zero torque control | `pos_goal = 0, vel_goal = 0, kp = 0, kd = 0, torque_ff = 0` |
| Hybrid control | `pos_goal = 3.14, vel_goal = 0, kp = 30, kd = 1, torque_ff = 1` |

## 3 Repository layout

```text
src/types.zig            RobotCmd / RobotData layouts used by the vendor ABI
src/vendor.zig           direct C++ ABI bindings: Sender and Receiver
src/timer.zig            monotonic 1 kHz timer (plain Zig)
src/motion.zig           stand-up helpers (plain Zig port of the demo)
src/lite3_motion_sdk.zig public Zig module
src/main.zig             stand-up demo
src/loopback_test.zig    Linux binding test, no robot required
src/tests.zig            host unit tests for layouts and motion math
lib/libdeeprobotics_legged_sdk_x86_64.so
lib/libdeeprobotics_legged_sdk_aarch64.so
build.zig
build.zig.zon
img/                     README images
```

## 4 Requirements

- Zig `0.17.1`:

  ```bash
  zig version
  ```

- A Linux target matching the official library:
  - development PC: usually `x86_64`;
  - Lite3 motion host: `aarch64`.
- At runtime: glibc and `libstdc++.so.6`. The official `.so` already depends on
  them, so a system that can run the DeepRobotics demo can run this one.
- No C++ compiler, no SDK headers, and no wrapper library are required to
  build.

## 5 Robot network setup

### 5.1 Motion host address

When connecting to the robot via Wi-Fi, check the IP address assigned to your
development host:

- if the network segment is `192.168.1.*`, the motion host is usually
  `192.168.1.120`;
- if the network segment is `192.168.2.*`, the motion host is usually
  `192.168.2.1`.

When connecting via the Ethernet port, the motion host is usually
`192.168.1.120`.

### 5.2 SSH username and password

Jueying Lite3 motion hosts may use one of these credential pairs:

| Username | Password |
| :-- | :-- |
| `ysc` | `'` (single quote) |
| `user` | `123456` |
| `firefly` | `firefly` |

### 5.3 Configure the robot data upload target

On the motion host:

```bash
cd ~/jy_exe/conf
vim network.toml
```

Typical contents:

```toml
ip = '192.168.1.102'  # IP address that receives robot state data
target_port = 43897
local_port = 43893
```

Set `ip` to:

- the motion host IP (`192.168.1.120` or `192.168.2.1`) if the demo runs on the
  robot motion host;
- the static IP of your development host if the demo runs on your PC.

### 5.4 Robot model parameters on older motion programs

Check the Deeprcs version on the motion host:

```bash
cd ~/jy_exe/scripts
./stop.sh
./run.sh
```

<img src="./img/imgCheckVersion.png"/>

If the username is `user` and **Deeprcs Version** is earlier than
**1.4.24(97)**, or if the username is `firefly` and **Deeprcs Version** is
earlier than **1.4.21(94)**, check `name.toml`:

```bash
cd ~/jy_exe/conf
vim name.toml
```

Change `name = standard_1` to `name = standard_2`. Newer versions do not need
this change. To print logs:

<img src="./img/newCheckVersion.png"/>

```bash
cd ~/jy_exe/scripts
./show_log.sh
```

Restart the motion program after editing configuration:

```bash
cd ~/jy_exe/scripts
sudo ./stop.sh
sudo ./restart.sh
```

## 6 Build

With Zig 0.17 available as `zig`:

```bash
zig build --summary all
zig build -Dtarget=x86_64-linux-gnu --summary all
zig build -Dtarget=aarch64-linux-gnu --summary all
```

Build an optimized binary:

```bash
zig build -Dtarget=aarch64-linux-gnu -Doptimize=ReleaseFast --summary all
```

Installed artifacts:

```text
zig-out/bin/Lite_motion_demo
zig-out/lib/libdeeprobotics_legged_sdk_<arch>.so
```

The executable contains the runpath `$ORIGIN/../lib`, so the `bin/` and `lib/`
layout works after copying `zig-out` as a whole. The official `.so` is a runtime
dependency; there is no wrapper library to install.

Run the host unit tests:

```bash
zig build test --summary all
```

Build and run the vendor-binding loopback test on any Linux host:

```bash
zig build loopback -Dtarget=x86_64-linux-gnu
zig-out/bin/lite3_loopback_test
```

The loopback test checks:

- the frame produced by the vendor `Sender::SendCmd`;
- the vendor zero-size control commands;
- `Receiver` construction, state parsing and `GetState`;
- the 1 kHz timer.

If you build on macOS, `zig build` skips the Linux-only artifacts and prints a
warning; `zig build test` still works.

## 7 How the vendor bindings work

`libdeeprobotics_legged_sdk_*.so` only exports C++ symbols. `src/vendor.zig`
declares the methods by their Itanium ABI names, for example:

```zig
extern fn @"_ZN6Sender7SendCmdER8RobotCmd"(self: *anyopaque, cmd: *const RobotCmd) void;
extern fn @"_ZN8Receiver8GetStateEv"(self: *anyopaque) *const RobotData;
```

The objects are constructed in over-aligned byte buffers. Their sizes and field
offsets are taken from the shipped binaries:

| Object | Size | Details |
| :-- | :-- | :-- |
| `Sender` | 248 bytes | `RobotCmd` at 0, `UDPSocket*` at 240 |
| `Receiver` | 368 bytes | `RobotData` at 0, `std::function` callback at 336 |
| `UDPSocket` | 104 bytes | `sockaddr_in` at 12, fd at 32 |

Vendor quirks handled by the binding:

1. The default `Sender()` constructor connects to `192.168.1.120:43897`, while
   the two-argument constructor in the official demo uses port `43893`.
   Constructing the two-argument version needs a libstdc++ `std::string`, so the
   binding uses the default constructor, patches `UDPSocket::address` and calls
   `connect()` again with the requested endpoint.
2. `Sender::SetCmd(code, value)` is broken in the shipped library: for a
   non-zero value, `CmdDone` copies from a null pointer and crashes. This
   binding does not expose `SetCmd`.
3. Zero-size commands (`0x113`, `0x114`, `0x31010c05`) are sent by the vendor as
   single-value frames (`type = 0`, `value = 0`, 12 bytes), not as empty
   parameter frames.
4. The `Receiver` constructor already starts the receive thread and binds
   `0.0.0.0:43897`; do not call `StartWork()` again.
5. Registering a callback needs `std::function<void(int)>`, which cannot be
   built without libstdc++ internals. The demo instead polls the IMU timestamp;
   `Receiver.snapshot()` also retries when `tick` changes during the copy.

The shipped x86_64 and aarch64 libraries are byte-identical to the current
upstream `main` branch, so these ABI constants are current. Re-check them if
DeepRobotics publishes a new SDK build.

## 8 Run

Run the demo through the build step:

```bash
zig build run -Dtarget=x86_64-linux-gnu
```

Or copy the installed `bin/` and `lib/` trees to the target:

```bash
scp -r zig-out <user>@<motion_host>:~/lite3-sdk
ssh <user>@<motion_host> '~/lite3-sdk/bin/Lite_motion_demo'
```

Keep the robot suspended for the first run. The demo takes control, moves the
joints to a stand-up pose over a few seconds, holds it, then returns control.

To use a different robot address:

```zig
var sender: sdk.Sender = undefined;
try sender.init("192.168.1.120", 43893);
```

## 9 Communication check and troubleshooting

MotionSDK uses UDP:

- robot state data is received on port `43897`;
- SDK commands are sent to the robot motion host on port `43893`.

Recommended checks:

1. Confirm your development host and the motion host are on the same network
   segment.
2. From the development host, ping the motion host.
3. SSH into the motion host, then ping the development host static IP.
4. If using a virtual machine, use bridged networking and a static IP.
5. Confirm `~/jy_exe/conf/network.toml` points to the host where the demo runs.
6. Run `zig-out/bin/lite3_loopback_test` on a Linux host to verify the bindings
   without a robot.
7. To check command sending, run only safe commands first.

Packet capture examples on the motion host:

```bash
# demo running on the robot motion host
sudo tcpdump -x port 43897 -i lo

# user account, demo running on development host through Wi-Fi
sudo tcpdump -x port 43897 -i p2p0

# user account, demo running on development host through Ethernet
sudo tcpdump -x port 43897 -i eth1

# firefly account, demo running on development host
sudo tcpdump -x port 43897 -i eth0
```

If no data is sent, check that the robot motion program is running:

```bash
top
```

Restart it if needed:

```bash
cd ~/jy_exe/scripts
sudo ./stop.sh
sudo ./restart.sh
```

## 10 API quick reference

Import the module:

```zig
const sdk = @import("lite3_motion_sdk");
```

### 10.1 Sender

```zig
var sender: sdk.Sender = undefined;
try sender.init("192.168.1.120", 43893);
defer sender.deinit();

sender.sendCmd(&robot_cmd);          // 240-byte RobotCmd
sender.robotStateInit();             // zero joints, acquire control (7 s)
sender.allJointBackZero();           // 0x31010c05
sender.controlGet(.robot);           // release control (2 s)
sender.controlGet(.sdk);             // acquire control
```

`robotStateInit()` blocks for about seven seconds, and `controlGet(.robot)`
blocks for about two seconds, matching the official library.

### 10.2 Receiver

```zig
var receiver: sdk.Receiver = undefined;
receiver.init();                     // starts the thread, binds 0.0.0.0:43897

const state_ptr = receiver.getState();   // vendor-owned pointer
const copy = receiver.snapshot();        // retried copy, race-free when tick advances
```

There is no callback API: a `std::function` cannot be built without libstdc++
internals. Poll the IMU timestamp or `tick` to detect state updates, as the demo
does.

### 10.3 Timer

```zig
var timer = try sdk.Timer.init(1);   // interval in ms (>= 1)
const start = timer.currentTime();

while (true) {
    timer.wait();                    // blocks until the next tick
    const now = timer.intervalTime(start);
    _ = now;
}
```

### 10.4 Types

- `RobotCmd` contains 12 `JointCmd` entries.
- `JointCmd` fields: `position`, `velocity`, `torque`, `kp`, `kd`.
- `RobotData` contains `tick`, `imu`, `joint_data`, `contact_force`.
- Leg order: `FL`, `FR`, `HL`, `HR`.
- Joint order per leg: `HipX`, `HipY`, `Knee`.
- `ImuData.buffer_float`: angles, angular velocities, accelerations (9 floats).

### 10.5 Motion helpers

```zig
sdk.getInitData(state.joint_data, time);
sdk.preStandUp(&cmd, time, &state);
sdk.standUp(&cmd, time, &state);
sdk.cubicSpline(init_pos, init_vel, goal_pos, goal_vel,
                run_time, cycle_time, total_time,
                &pos, &next, &next2);
```

## 11 Demo flow

<img src="./img/demoFlowEN.png"/>

1. Construct `Receiver`; the vendor thread starts and binds `43897`.
2. Construct `Sender` and connect it to the motion host.
3. Start the 1 ms timer.
4. Call `robotStateInit()` to reset joints and acquire control.
5. Record the initial joint data with `getInitData()`.
6. Generate commands with `preStandUp()` and `standUp()`.
7. Send commands only after seeing a robot-state update.
8. Return control with `controlGet(.robot)`.

## 12 Use from another Zig package

`build.zig.zon`:

```zig
.{
    .name = .my_lite3_app,
    .version = "0.1.0",
    .fingerprint = 0x0000000000000000, // Replace with the value suggested by `zig build`.
    .minimum_zig_version = "0.17.1",
    .dependencies = .{
        .lite3_motion_sdk = .{
            .path = "../Lite3_MotionSDK_Zig",
        },
    },
    .paths = .{ "build.zig", "build.zig.zon", "src" },
}
```

`build.zig`:

```zig
const std = @import("std");

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    const sdk_dep = b.dependency("lite3_motion_sdk", .{
        .target = target,
        .optimize = optimize,
    });

    const exe = b.addExecutable(.{
        .name = "my_lite3_app",
        .root_module = b.createModule(.{
            .root_source_file = b.path("src/main.zig"),
            .target = target,
            .optimize = optimize,
            .link_libc = true,
            .imports = &.{
                .{
                    .name = "lite3_motion_sdk",
                    .module = sdk_dep.module("lite3_motion_sdk"),
                },
            },
        }),
    });
    b.installArtifact(exe);

    // Install the matching official library next to the executable.
    const suffix = switch (target.result.cpu.arch) {
        .x86_64 => "x86_64",
        .aarch64 => "aarch64",
        else => @panic("unsupported target"),
    };
    const lib_name = b.fmt("libdeeprobotics_legged_sdk_{s}.so", .{suffix});
    const install_lib = b.addInstallFile(
        sdk_dep.path(b.fmt("lib/{s}", .{lib_name})),
        b.fmt("lib/{s}", .{lib_name}),
    );
    b.getInstallStep().dependOn(&install_lib.step);
}
```

The module already adds the `$ORIGIN/../lib` runpath. Keep the executable in
`zig-out/bin` and the official `.so` in `zig-out/lib`.

## 13 Other notes

1. The Lite3 motion host is ARM/aarch64. Build with
   `-Dtarget=aarch64-linux-gnu` for the robot.
2. Wi-Fi latency and packet loss can affect high-frequency controllers. Prefer
   Ethernet for control experiments.
3. `src/vendor.zig` depends on the current vendor ABI (symbol names, object
   sizes and offsets). A new DeepRobotics SDK release may require updating
   those constants.
4. Unlike the `pure-zig` branch, this version still needs the official `.so`
   and its glibc/libstdc++ runtime.
5. The official `main.cpp` ships with `Sender::SendCmd` commented out. This
   demo enables it after the first state packet so that the stand-up sequence
   actually runs. Comment out the `sendCmd` call in `src/main.zig` to match the
   official demo's compute-only default.
