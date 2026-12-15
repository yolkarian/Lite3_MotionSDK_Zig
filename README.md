# Jueying Lite3 Motion SDK (Pure Zig, Zig 0.17)

[简体中文](./README_ZH.md)

<img src="./img/testFlowEN.png"/>

A pure Zig reimplementation of the DeepRobotics Jueying Lite3 Motion SDK.

The previous fork wrapped a prebuilt C++ shared library with a hand-written C
ABI shim and then translated those C headers into Zig. That required four
layers, two binary blobs per architecture and a libstdc++ runtime. This version
removes all of them:

- no `libdeeprobotics_legged_sdk_*.so`;
- no `libdeeprobotics_legged_wrapped_sdk_*.so`;
- no C or C++ sources, no Eigen, no `translate-c`;
- no libc for the demo: it is a single statically linked binary;
- one Zig module with native Zig types, plus an optional C ABI library.

The wire protocol was recovered from the vendor libraries (see
[Protocol](#7-protocol)). It is not an official DeepRobotics implementation.

> **Upstream status:** DeepRobotics now recommends
> [rl_training](https://github.com/DeepRoboticsLab/rl_training) and
> [Lite3_rl_deploy](https://github.com/DeepRoboticsLab/Lite3_rl_deploy).
> This repository remains a pure-Zig implementation of the legacy MotionSDK.

> **Safety notice:** Joint-level control can move the robot unexpectedly. Keep
> the robot suspended on a test stand, keep people at least 5 m away, verify
> communication first, and be ready to emergency-stop or stop `jy_exe` on the
> robot.

## 1 Current status

- Build system: Zig build system, tested with Zig `0.17.1`.
- Supported targets: `x86_64-linux` and `aarch64-linux` (glibc or musl; the
  binary makes raw syscalls and does not link libc).
- Artifacts:
  - `zig-out/bin/Lite_motion_demo` — stand-up demo;
  - `zig-out/bin/lite3_loopback_test` — transport test, no robot required;
  - `zig-out/bin/lite3_hw_test` — staged hardware validation tool (`stage0`..`stage6`, `homing`, `single-joint`; `stage5` is the full four-leg stand cycle);
  - `zig-out/lib/liblite3_motion_sdk.a` — optional C ABI library;
  - `zig-out/include/` — C headers for the C ABI library.
- Unit tests run on the build host with `zig build test`.
- The upstream C++ SDK and its headers are no longer part of this repository.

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
src/protocol.zig         wire types, frame encode/decode, command codes
src/sdk.zig              Sender, Receiver and Timer (Linux, raw syscalls)
src/motion.zig           pure Zig port of the stand-up demo helpers
src/c_api.zig            C ABI exports (Sender_*, Receiver_*, UDPSocket_*, ...)
src/lite3_motion_sdk.zig public Zig module
src/main.zig             stand-up demo
src/loopback_test.zig    Linux transport test, no robot required
src/hw_test.zig          staged hardware validation tool (stage0..stage6, homing, single-joint)
src/tests.zig            host unit tests for protocol and motion math
include/lite3_motion_sdk.h C umbrella header (compatible with the old wrapper)
include/wrapped/*.h      C ABI declarations
tests/c_api_test.c       C ABI test program
build.zig                Zig build script
build.zig.zon            Zig package manifest
img/                     README images
```

## 4 Requirements

- Zig `0.17.1`:

  ```bash
  zig version
  ```

- A Linux target matching where the binary runs:
  - development PC: usually `x86_64`;
  - Lite3 motion host: `aarch64`.
- No SDK `.so` files and no C/C++ toolchain are required on the target.
- Optional C ABI: a C compiler, libc and pthread. The Zig demo remains
  libc-free; only `liblite3_motion_sdk.a` uses libc/pthread.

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

`target_port` must stay `43897`; `local_port` must stay `43893`. Both values are
compiled into `src/protocol.zig`.

### 5.4 Robot model parameters on older motion programs

Check Deeprcs version on the motion host:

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

Installed artifacts are written to `zig-out/`:

```text
zig-out/bin/Lite_motion_demo
```

The binary is statically linked. Copy it to the target and run it; there is no
`LD_LIBRARY_PATH` setup and no companion `.so` file.

Run the host unit tests (these do not need a Linux target):

```bash
zig build test --summary all
```

Build the C ABI library, headers and test:

```bash
zig build c-test -Dtarget=x86_64-linux-gnu
```

This installs:

```text
zig-out/lib/liblite3_motion_sdk.a
zig-out/include/lite3_motion_sdk.h
zig-out/include/wrapped/*.h
zig-out/bin/lite3_c_api_test
```

Run the C test on a Linux host:

```bash
zig-out/bin/lite3_c_api_test
```

Link the library from C:

```bash
cc -std=c11 -I zig-out/include -I zig-out/include/wrapped \
   app.c zig-out/lib/liblite3_motion_sdk.a -lpthread -Wl,-z,noexecstack -o app
```

Build the transport test (run it on any Linux host):

```bash
zig build loopback -Dtarget=x86_64-linux-gnu
zig-out/bin/lite3_loopback_test
```

Build the staged hardware test tool (run against a live Lite3, starting from
read-only `stage0` and `stage1` before arming higher stages):

```bash
zig build hw-test -Dtarget=x86_64-linux-gnu
zig-out/bin/lite3_hw_test stage0
zig-out/bin/lite3_hw_test stage1
zig-out/bin/lite3_hw_test stage6 --dry-run
```

`homing` and `stage5` first smooth-ramp the robot to the folded pre-homing pose
(at most about 0.8 rad/s peak) when the joints are already calibrated, then
release control and send `0x31010c05`, so a large starting pose difference does
not make the homing routine swing the joints fast. Uncalibrated readings skip
the ramp and home directly.

If you build on macOS, `zig build` skips the Linux-only demo and prints a
warning; `zig build test` still works.

## 7 Protocol

Every UDP datagram is a 12-byte little-endian header followed by an optional
payload:

| Offset | Type | Meaning |
| :-- | :-- | :-- |
| 0 | `u32` | command code |
| 4 | `u32` | value (`type = 0`) or payload size (`type = 1`) |
| 8 | `u8` | type: `0` single value, `1` parameter block |
| 9 | 3 bytes | message counter; the vendor always sends `0` |
| 12 | bytes | payload |

Commands used by this SDK:

| Code | Direction | Payload | Meaning |
| :-- | :-- | :-- | :-- |
| `0x0906` | robot → host | 336-byte `RobotData` | state update |
| `0x111` | host → robot | 240-byte `RobotCmd` | joint command |
| `0x113` | host → robot | none (single value 0) | release control to the robot |
| `0x114` | host → robot | none (single value 0) | acquire control for the SDK |
| `0x31010c05` | host → robot | none (single value 0) | move all joints back to zero |

Ports:

- host receives state on UDP `43897` (bind `0.0.0.0`);
- robot receives commands on UDP `43893`;
- default robot address: `192.168.1.120`.

The payloads are the raw C-layout structs from the original SDK. Their sizes
and offsets are asserted at compile time in `src/protocol.zig`:

```zig
RobotCmd  = 240 bytes   (12 x JointCmd, 20 bytes each)
RobotData = 336 bytes   (tick + imu + 12 x JointData + 12 x f64 contact forces)
```

The vendor's `Sender::CmdDone` has a bug for non-zero single-value commands:
`Sender::SetCmd(code, value)` passes a null parameter pointer while `CmdDone`
still copies `value` bytes from it, causing a segmentation fault. This
implementation fixes that and always sends a 12-byte single-value frame.

`controlGet(.robot)` matches the vendor sequence: it sends a damping command
(`kd = 5.0`, all other fields `0`, on all 12 joints), sleeps 2 seconds, and
then sends `0x113` (`type = 0`, `value = 0`).

The protocol is recovered from the vendor binaries; verify it on a suspended
robot before trusting it with a live machine.

## 8 Run

Run the demo through the build step:

```bash
zig build run -Dtarget=x86_64-linux-gnu
```

Or copy the installed binary to the target:

```bash
scp zig-out/bin/Lite_motion_demo <user>@<motion_host>:~/
ssh <user>@<motion_host> '~/Lite_motion_demo'
```

Keep the robot suspended for the first run. The demo takes control, moves the
joints to a stand-up pose over a few seconds, holds it, then returns control.

To use a different robot address, change the two arguments of
`Sender.init(ip, port)`:

```zig
var sender = try sdk.Sender.init("192.168.1.120", 43893);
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
6. Run `zig-out/bin/lite3_loopback_test` on a Linux host to verify the
   transport without a robot.
7. To check command sending, run only safe commands first. If the robot can
   reset to zero, SDK-to-robot command transmission is working.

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
var sender = try sdk.Sender.init("192.168.1.120", 43893);
defer sender.deinit();

sender.sendCmd(&robot_cmd);                         // 0x111 + 240-byte payload, positions clipped
sender.robotStateInit();                            // zero joints, acquire control
sender.allJointBackZero();                          // 0x31010c05
sender.controlGet(.robot);                          // 0x113, release control
sender.controlGet(.sdk);                            // 0x114, acquire control
sender.setCmd(code, value);                         // arbitrary single-value command
```

`robotStateInit()` blocks for about seven seconds, and `controlGet(.robot)`
sends damping (`kd = 5.0` on all 12 joints) and blocks for about two seconds
before releasing control. Both match the vendor library.

`sendCmd()` (and the C `Sender_sendCmd`) clips `position` targets to the
Lite3 joint limits `sdk.joint_pos_lower` / `sdk.joint_pos_upper` (HipX
`[-0.530, 0.530]`, HipY `[-3.500, 0.320]`, Knee `[0.349, 2.800]` rad, from
Lite3_rl_deploy) whenever `kp != 0`. Joints with `kp == 0` (zero-torque,
damping, velocity or pure torque control), gains, velocity and torque are sent
unchanged; the SDK does no other command checks. The `controlGet(.robot)`
damping frame is sent unclipped, byte-identical to the vendor library.

The clip is on by default and is a per-`Sender` setting, so the vendor-style
calls stay unchanged:

```zig
sender.clip_joint_limits = false;                   // send position targets unchanged
```

From C: `Sender_setJointLimitClip(sender, false)`.

### 10.2 Receiver

```zig
var receiver = try sdk.Receiver.init();             // bind 0.0.0.0:43897
defer receiver.deinit();

receiver.registerCallback(onUpdate, user_data);     // before or after start(), also inside a callback
try receiver.start();

const state = receiver.getState();                  // 336-byte copy, race-free
```

For tests or custom ports, use `Receiver.initOn(ip, port)` and
`receiver.boundPort()`.

The callback runs on the receive thread and receives `0x0906`:

```zig
fn onUpdate(code: u32, user_data: ?*anyopaque) void { ... }
```

When `registerCallback` returns, the previous callback is not running and will
not be called again, so its `user_data` can be freed.

`getState()` returns a value, not a pointer. Re-read it every control tick.

If the receive socket fails with an unrecoverable error, the receive thread
logs `Lite3 receive thread stopped: <errno>` and exits; transient errors are
retried. `RobotData.tick` stops advancing in that case.

### 10.3 Timer

```zig
var timer = try sdk.Timer.init(1);                  // interval in ms (>= 1)
const start = timer.currentTime();

while (true) {
    timer.wait();                                   // blocks until the next tick
    const now = timer.intervalTime(start);
    _ = now;
}
```

`wait()` uses `CLOCK_MONOTONIC` with absolute-time sleep and drains missed
periods in one step (like Linux `timerfd`), so blocking calls such as
`robotStateInit()` never cause a catch-up burst.

### 10.4 Types

- `RobotCmd` contains 12 `JointCmd` entries (`flLeg()` / `frLeg()` / `hlLeg()` / `hrLeg()`).
- `JointCmd` fields: `position`, `velocity`, `torque`, `kp`, `kd`.
- `RobotData` contains `tick`, `imu`, `joint_data`, `contact_force`.
- Leg order: `FL`, `FR`, `HL`, `HR`.
- Joint order per leg: `HipX`, `HipY`, `Knee`.
- `ImuData` provides `buffer_float` plus `angleRoll()` / `anglePitch()` /
  `angleYaw()`, `angularVelocity*()`, and `accX()` / `accY()` / `accZ()`.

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

The demo follows this sequence:

1. Create `Sender`, `Receiver` and `Timer`.
2. Register a receiver callback to detect robot-state updates (`0x0906`).
3. Start the receiver and initialize a 1 ms timer.
4. Call `robotStateInit()` to reset joints and acquire control.
5. Record the initial joint data with `getInitData()`.
6. Generate commands with `preStandUp()` and `standUp()`.
7. Send commands only after receiving fresh robot data.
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
            .imports = &.{
                .{
                    .name = "lite3_motion_sdk",
                    .module = sdk_dep.module("lite3_motion_sdk"),
                },
            },
        }),
    });
    b.installArtifact(exe);
}
```

There are no runtime libraries to copy and no runpath to configure.

## 13 C API

The C ABI mirrors the old hand-written wrapper and is implemented entirely in
Zig. It is built as `liblite3_motion_sdk.a`; no C++ source or wrapper `.so` is
involved. The restored headers under `include/` keep the old names:
`Sender_create`, `Sender_sendCmd`, `Receiver_startWork`,
`Receiver_getState`, `DRTimer_*`, `Command_*`, `UDPSocket_*`, `UDPServer_*`,
`preStandUp`, `standUp`, `getInitData`, `cubicSpline`, `swingToAngle`.

```c
#include "lite3_motion_sdk.h"

int main(void) {
    SenderHandle sender = Sender_create();
    if (!sender) return 1;

    RobotCmd command;
    memset(&command, 0, sizeof command);
    Sender_robotStateInit(sender);
    Sender_sendCmd(sender, &command);
    Sender_destroy(sender);
    return 0;
}
```

Build it with:

```bash
cc -std=c11 -I zig-out/include -I zig-out/include/wrapped \
   main.c zig-out/lib/liblite3_motion_sdk.a -lpthread -Wl,-z,noexecstack -o main
```

The C library links libc and pthread because `Receiver` and `UDPSocket` use
threads. The Zig demo does not; it stays a libc-free static binary.

C ABI notes:

- Handles are opaque `void*`/struct pointers; destroy functions free them.
- `Receiver_create` starts the receive thread, like the old vendor wrapper;
  `Receiver_startWork` is idempotent.
- `Receiver_getState` returns a pointer to internal state that is updated live
  whenever a `0x0906` packet arrives, so acquiring it once before the control
  loop (as in the original `main.c`) works directly. Reads through it can mix
  two packets; `Receiver_copyState(handle, &out)` copies a consistent snapshot.
- `Receiver_registerCallback` and the `UDPSocket` callback setters are
  synchronized with the receive thread: callbacks run on the receive thread,
  and when a setter returns, the previous callback is no longer running.
- `Sender_setJointLimitClip(handle, enabled)` turns the `Sender_sendCmd`
  joint-limit clip on (default) or off.
- `UDPSocket_Create(fd, ...)` with `fd >= 0` borrows that socket;
  `UDPSocket_Destroy` leaves it open. Sockets created with `fd < 0` are closed.
  `use_connect` is accepted for compatibility and has no effect.
- `Command_CreateWithParameters` keeps the caller's pointer, matching the old
  wrapper. Keep the buffer alive until `Command_Destroy`.
- `DRTimer_interrupt` blocks until the next tick and returns `false` (or `true`
  if the timer was not initialized), matching the vendor timer's loop pattern.
- `kDegree2Radian` is a `static const` in `motionexample.h`, and the headers
  have include guards, so including them across multiple C files is safe.
- The C API accepts numeric IPv4 or a hostname (`getaddrinfo`); the pure-Zig
  `Sender.init` takes a numeric IPv4 string only.
- Zig object files do not carry a `.note.GNU-stack` section. Add
  `-Wl,-z,noexecstack` when linking with a non-Zig compiler to mark the stack
  non-executable and silence the linker warning.

## 14 Other notes

1. The Lite3 motion host is ARM/aarch64. Build with
   `-Dtarget=aarch64-linux-gnu` for the robot.
2. Wi-Fi latency and packet loss can affect high-frequency controllers. Prefer
   Ethernet for control experiments.
3. The protocol in this repository was reverse-engineered from the vendor
   binaries and is not supported by DeepRobotics. Firmware updates may change
   it.
4. The official `main.cpp` ships with `Sender::SendCmd` commented out. This
   demo enables it after the first `0x0906` state packet so the stand-up
   sequence runs; comment out `sender.sendCmd(...)` in `src/main.zig` for a
   compute-only dry run.
