# Jueying Lite3 Motion SDK (Zig 0.17)

[简体中文](./README_ZH.md)

<img src="./img/testFlowEN.png"/>

This repository contains a Zig 0.17-compatible build of the DeepRobotics Jueying Lite3 MotionSDK wrapper.
It builds:

- a C demo executable: `Lite_motion_demo` from `main.c`;
- a Zig demo executable: `Lite_motion_demo_zig` from `main.zig`;
- a static helper library: `libLite_motion_demo_lib.a` from `src/motionexample.cpp`;
- Zig modules that can be imported by this package or by another Zig build package.

> **Safety notice:** Joint-level control can move the robot unexpectedly. Keep the robot suspended on a test stand, keep people at least 5 m away, verify communication first, and be ready to emergency-stop or stop `jy_exe` on the robot.

## Contents

1. [Current status](#1-current-status)
2. [MotionSDK control model](#2-motionsdk-control-model)
3. [Repository layout](#3-repository-layout)
4. [Requirements](#4-requirements)
5. [Robot network setup](#5-robot-network-setup)
6. [Build with Zig 0.17](#6-build-with-zig-017)
7. [Use from another Zig package](#7-use-from-another-zig-package)
8. [Run](#8-run)
9. [Communication check and troubleshooting](#9-communication-check-and-troubleshooting)
10. [API quick reference](#10-api-quick-reference)
11. [Demo flow](#11-demo-flow)
12. [Other notes](#12-other-notes)

## 1 Current status

- Build system: Zig build system, tested with Zig `0.17.1`.
- Supported build targets: `x86_64-linux-gnu` and `aarch64-linux-gnu`.
- Bundled SDK libraries:
  - `lib/libdeeprobotics_legged_sdk_x86_64.so`
  - `lib/libdeeprobotics_legged_wrapped_sdk_x86_64.so`
  - `lib/libdeeprobotics_legged_sdk_aarch64.so`
  - `lib/libdeeprobotics_legged_wrapped_sdk_aarch64.so`
- This fork does **not** use the old CMake / `main.cpp` workflow. Use `zig build` instead.

Exposed Zig modules:

| Module | Purpose |
| :-- | :-- |
| `lite3_motion_sdk` | Recommended module for Zig-only development. It translates the SDK wrapper and demo helper headers together, so `RobotCmd` / `RobotData` are shared types. |
| `motion_sdk` | Raw wrapped SDK C API only. Use this if you do not need the demo helper functions. |
| `motionexample` | Raw demo helper C API. Kept for compatibility; when imported together with `motion_sdk`, duplicate translated C types may require pointer casts. |
| `Lite3_MotionSDK` | Legacy alias for the raw SDK module. |

Upstream SDK changelog retained from the original README:

- `V1.0` (2023-03-31): first release.
- `V1.1` (2023-05-16): added `RegisterCallBack` in `received.h`; demo printout changed from joint torque to IMU angular acceleration.
- `V1.2` (2024-01-25): added `OnMessageUpdate(uint32_t code)` / `is_message_updated_`; command sending is intended to happen only after SDK receives robot data update instruction `0x0906`.

## 2 MotionSDK control model

**MotionSDK** exposes five joint-level control parameters:

```text
pos_goal, vel_goal, kp, kd, torque_ff
```

When SDK sends joint commands to the robot, the underlying controller gives SDK commands priority and distributes them to the 12 joints. The final joint command is:

```text
T = kp * (pos_goal - pos_real) + kd * (vel_goal - vel_real) + torque_ff
```

The motor driver converts the final joint torque command into desired current and performs closed-loop control at 20 kHz.

If the underlying controller does not receive SDK commands for more than about 1 second, it retrieves control, enters damping protection mode, and later clears joint commands.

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
build.zig                         Zig 0.17 build script
build.zig.zon                     Zig package manifest
main.c                            C demo
main.zig                          Zig demo
include/lite3_motion_sdk.h        Combined header for the recommended Zig module
include/wrapped.h                 Umbrella C wrapper header translated by Zig
include/wrapped/*.h               C wrapper API headers
include/motionexample.h           Demo motion helper API
src/motionexample.cpp             Demo stand-up helper implementation
lib/*.so                          Prebuilt DeepRobotics SDK shared libraries
lib/eigen3                        Vendored Eigen headers used by motionexample.cpp
URDF                              Robot model files
```

## 4 Requirements

- Linux development host or robot motion host.
- Zig `0.17.1`. Make sure the Zig 0.17 executable you use is on `PATH` or invoke it explicitly.

  ```bash
  zig version
  ```

  Expected output:

  ```text
  0.17.1
  ```

- A target architecture matching where you will run the executable:
  - development PC: usually `x86_64`;
  - Lite3 motion host: usually `aarch64`.
- Runtime access to the matching `.so` files in `lib/`.

## 5 Robot network setup

### 5.1 Motion host address

When connecting to the robot via Wi-Fi, check the IP address assigned to your development host:

- if the network segment is `192.168.1.*`, the motion host is usually `192.168.1.120`;
- if the network segment is `192.168.2.*`, the motion host is usually `192.168.2.1`.

When connecting via the Ethernet port, the motion host is usually `192.168.1.120`.

### 5.2 SSH username and password

Jueying Lite3 motion hosts may use one of these credential pairs:

| Username | Password |
| :-- | :-- |
| `ysc` | `'` (single quote) |
| `user` | `123456` |
| `firefly` | `firefly` |

Try them with:

```bash
ssh <username>@<motion_host_ip>
```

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

- the motion host IP (`192.168.1.120` or `192.168.2.1`) if this SDK runs on the robot motion host;
- the static IP of your development host (`192.168.1.xxx` or `192.168.2.xxx`) if this SDK runs on your PC.

### 5.4 Configure robot model parameters on older motion programs

This original README section is still relevant for older robot software.

Check Deeprcs version on the motion host:

```bash
cd ~/jy_exe/scripts
./stop.sh
./run.sh
```

<img src="./img/imgCheckVersion.png"/>

If the username is `user` and **Deeprcs Version** is earlier than **1.4.24(97)**, or if the username is `firefly` and **Deeprcs Version** is earlier than **1.4.21(94)**, check `name.toml`:

```bash
cd ~/jy_exe/conf
vim name.toml
```

If it contains:

```toml
name = standard_1
```

change it to:

```toml
name = standard_2
```

If the newer version screen is shown, no `name.toml` change is needed. To print logs:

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

### 5.5 Configure the SDK send target if needed

The demos currently use:

```c
SenderHandle send_cmd = Sender_create();
```

`Sender_create()` uses the default destination compiled into the wrapped SDK. If your robot uses a different motion host IP or port, change the demo to use:

```c
SenderHandle send_cmd = Sender_createWithIpPort("192.168.1.120", 43893);
```

The Zig demo can call the same translated C function.

## 6 Build with Zig 0.17

With Zig 0.17 available as `zig`:

```bash
zig build --summary all
```

The default target is the native host target. You can also use Zig's standard `-Dtarget` option:

```bash
zig build -Dtarget=x86_64-linux-gnu --summary all
zig build -Dtarget=aarch64-linux-gnu --summary all
```

The legacy shortcut is still supported:

```bash
zig build -Dplatform=x86_64 --summary all
zig build -Dplatform=aarch64 --summary all
```

Build optimized binaries:

```bash
zig build -Doptimize=ReleaseFast --summary all
zig build -Dtarget=aarch64-linux-gnu -Doptimize=ReleaseFast --summary all
```

Installed artifacts are written to `zig-out/`:

```text
zig-out/bin/Lite_motion_demo
zig-out/bin/Lite_motion_demo_zig
zig-out/lib/libLite_motion_demo_lib.a
```

If you want to keep x86_64 and aarch64 outputs at the same time, use separate prefixes:

```bash
zig build -Dtarget=x86_64-linux-gnu --prefix zig-out-x86_64
zig build -Dtarget=aarch64-linux-gnu --prefix zig-out-aarch64
```

## 7 Use from another Zig package

This repository includes `build.zig.zon` and can be consumed by another Zig build package without CMake.
The recommended module for Zig-only development is `lite3_motion_sdk`.

**Runtime shared libraries are not installed automatically by module import.** Importing `dep.module("lite3_motion_sdk")` makes the SDK available for compilation and linking, but it does not by itself copy the bundled DeepRobotics `.so` files into the consumer package's install prefix. A consumer package should also install `lite3_dep.namedLazyPath("runtime_libs")` if it wants a self-contained `zig-out` layout.

Example consumer `build.zig.zon` using a local path dependency:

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
    .paths = .{
        "build.zig",
        "build.zig.zon",
        "src",
    },
}
```

Example consumer `build.zig`:

```zig
const std = @import("std");

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    const lite3_dep = b.dependency("lite3_motion_sdk", .{
        .target = target,
        .optimize = optimize,
    });

    const exe = b.addExecutable(.{
        .name = "my_lite3_app",
        .root_module = b.createModule(.{
            .root_source_file = b.path("src/main.zig"),
            .target = target,
            .optimize = optimize,
            .imports = &.{
                .{
                    .name = "lite3_motion_sdk",
                    .module = lite3_dep.module("lite3_motion_sdk"),
                },
            },
        }),
    });

    b.installArtifact(exe);

    // Important: Zig does not automatically install a dependency's runtime
    // shared libraries just because a module is imported. This copies the
    // target-specific DeepRobotics .so files into zig-out/lib.
    b.installDirectory(.{
        .source_dir = lite3_dep.namedLazyPath("runtime_libs"),
        .install_dir = .lib,
        .install_subdir = "",
    });
}
```

The `lite3_motion_sdk` module adds `$ORIGIN/../lib` as an ELF runpath. With the `installDirectory` call above, an installed executable in `zig-out/bin` can find the copied libraries in `zig-out/lib` without `LD_LIBRARY_PATH`.

Example Zig code:

```zig
const std = @import("std");
const sdk = @import("lite3_motion_sdk");

pub fn main() void {
    var cmd = std.mem.zeroes(sdk.RobotCmd);
    _ = &cmd;

    const sender = sdk.Sender_create();
    defer sdk.Sender_destroy(sender);
}
```

At runtime, the final executable still needs the matching DeepRobotics shared libraries. The recommended consumer build snippet above installs them into `zig-out/lib`; for custom deployment, copy the same `.so` files beside your executable's expected library directory or set `LD_LIBRARY_PATH` manually.

## 8 Run

The default build copies the matching DeepRobotics SDK shared libraries into `zig-out/lib`, and the executables contain `$ORIGIN/../lib` runpath entries.

Run the C demo through the build step:

```bash
zig build run
```

Or run installed artifacts directly:

```bash
zig-out/bin/Lite_motion_demo
zig-out/bin/Lite_motion_demo_zig
```

If you deploy files into a different layout, either keep the executable in a `bin/` directory with the `.so` files in sibling `lib/`, or set `LD_LIBRARY_PATH` manually.

For cross-compiled `aarch64` artifacts, copy the executable and the matching `lib/*aarch64.so` files to the ARM host, then set `LD_LIBRARY_PATH` there.

> The C demo keeps `Sender_sendCmd(send_cmd, &robot_joint_cmd);` commented out by default. The Zig demo currently sends commands when robot data updates. Do not run the Zig demo on a real robot until communication and command values are verified.

## 9 Communication check and troubleshooting

MotionSDK uses UDP:

- robot state data is received on port `43897`;
- SDK commands are sent to the robot motion host on port `43893`.

Recommended checks:

1. Confirm your development host and the motion host are on the same network segment.
2. From the development host, ping the motion host.
3. SSH into the motion host, then ping the development host static IP.
4. If using a virtual machine, use bridged networking and a static IP.
5. Confirm `~/jy_exe/conf/network.toml` points to the host where the SDK executable runs.
6. Print IMU or joint data in the SDK to confirm state packets are being received. Some upstream demos also print `No data from the robot was received!!!!!!` when no robot data arrives.
7. To check command sending, run only safe commands first. If the robot can reset to zero, SDK-to-robot command transmission is working.

Packet capture examples on the motion host:

```bash
# SDK running on the robot motion host
sudo tcpdump -x port 43897 -i lo

# user account, SDK running on development host through Wi-Fi
sudo tcpdump -x port 43897 -i p2p0

# user account, SDK running on development host through Ethernet
sudo tcpdump -x port 43897 -i eth1

# firefly account, SDK running on development host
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

After communication and command values are verified, you can enable real command sending in `main.c` by uncommenting:

```c
Sender_sendCmd(send_cmd, &robot_joint_cmd);
```

## 10 API quick reference

### 10.1 Sender

From `include/wrapped/sender.h`:

```c
SenderHandle Sender_create(void);
SenderHandle Sender_createWithIpPort(const char *ip, uint16_t port);
void Sender_destroy(SenderHandle handle);
void Sender_robotStateInit(SenderHandle handle);
void Sender_sendCmd(SenderHandle handle, const RobotCmd *robot_cmd);
void Sender_controlGet(SenderHandle handle, uint32_t mode); // ROBOT or SDK
```

### 10.2 Receiver

From `include/wrapped/receiver.h`:

```c
typedef void (*ReceiverCallback)(int instruction, void *user_data);

ReceiverHandle *Receiver_create(void);
void Receiver_destroy(ReceiverHandle *handle);
void Receiver_startWork(ReceiverHandle *handle);
void Receiver_registerCallback(
    ReceiverHandle *handle,
    ReceiverCallback callback,
    void *user_data
);
RobotData *Receiver_getState(ReceiverHandle *handle);
```

The demos treat instruction `0x0906` as a robot-state update notification.

### 10.3 Timer

From `include/wrapped/dr_timer.h`:

```c
DRTimerHandle *DRTimer_create(void);
void DRTimer_destroy(DRTimerHandle *timer);
void DRTimer_init(DRTimerHandle *timer, int ms);
bool DRTimer_interrupt(DRTimerHandle *timer);
double DRTimer_getCurrentTime(DRTimerHandle *timer);
double DRTimer_getIntervalTime(DRTimerHandle *timer, double start_time);
```

### 10.4 Robot data and command structures

From `include/wrapped/robot_types.h`:

- `RobotData` contains `tick`, `imu`, `joint_data`, and `contact_force`.
- `RobotCmd` contains 12 `JointCmd` entries.
- Leg order: `FL`, `FR`, `HL`, `HR`.
- Joint order per leg: `HipX`, `HipY`, `Knee`.
- `JointCmd` fields: `position`, `velocity`, `torque`, `kp`, `kd`.

### 10.5 Motion example helpers

From `include/motionexample.h`:

```c
void getInitData(LegData data, double time);
void preStandUp(RobotCmd *cmd, double time, const RobotData *data_state);
void standUp(RobotCmd *cmd, double time, const RobotData *data_state);
```

### 10.6 Zig usage

Recommended import:

```zig
const sdk = @import("lite3_motion_sdk");
```

Because `lite3_motion_sdk` translates `wrapped.h` and `motionexample.h` together, functions such as `preStandUp()` and `Sender_sendCmd()` share the same `RobotCmd` / `RobotData` types.

Compatibility imports are still available:

```zig
const motion_sdk = @import("motion_sdk");
const motionexample = @import("motionexample");
```

When using those two raw modules together, translated C types are duplicated across modules and pointer casts may be required.

## 11 Demo flow

<img src="./img/demoFlowEN.png"/>

The demos follow this sequence:

1. Create `Sender`, `Receiver`, and `DRTimer` handles.
2. Register a receiver callback to detect robot-state updates (`0x0906`).
3. Start the receiver and initialize a 1 ms control timer.
4. Call `Sender_robotStateInit()` to reset joints and acquire control.
5. Record initial joint data with `getInitData()`.
6. Generate commands with `preStandUp()` and `standUp()`.
7. Send commands only after receiving fresh robot data.
8. Return control with `Sender_controlGet(send_cmd, ROBOT)`.

## 12 Other notes

1. The Lite3 motion host is ARM/aarch64. Build with `-Dtarget=aarch64-linux-gnu` or `-Dplatform=aarch64` when running on the motion host.
2. Wi-Fi latency and packet loss can affect high-frequency controllers. Prefer Ethernet for control experiments.
3. The `lib/eigen3` directory is vendored third-party code; its upstream documentation is intentionally left unchanged.
