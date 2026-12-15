# 绝影 Lite3 Motion SDK（纯 Zig，Zig 0.17）

[English](./README.md)

<img src="./img/testFlow.png"/>

这是对云深处（DeepRobotics）绝影 Lite3 Motion SDK 的纯 Zig 重写。

旧版本用一层手写 C ABI shim 包装预编译的 C++ 动态库，再把 C 头文件翻译成
Zig，整个链路有四层、每种架构两个二进制 blob，并且依赖 libstdc++。本版本把
这些全部删除：

- 不再需要 `libdeeprobotics_legged_sdk_*.so`；
- 不再需要 `libdeeprobotics_legged_wrapped_sdk_*.so`；
- 没有 C/C++ 源码、没有 Eigen、没有 `translate-c`；
- demo 不链接 libc：单个静态链接二进制；
- 只有一个 Zig 模块，类型是原生 Zig 类型；另提供可选的 C ABI 库。

通信协议是从厂商二进制中逆向出来的（见[协议](#7-协议)），并非云深处官方实现。

> **上游状态：** 云深处现在推荐使用
> [rl_training](https://github.com/DeepRoboticsLab/rl_training) 和
> [Lite3_rl_deploy](https://github.com/DeepRoboticsLab/Lite3_rl_deploy)。
> 本仓库仍然是旧版 MotionSDK 的纯 Zig 实现。

> **安全提示：** 关节级控制可能让机器人意外运动。首次运行请把机器人吊在测试
> 架上，人员保持 5 m 以上距离，先确认通信正常，并随时准备急停或在机器人上
> 停止 `jy_exe`。

## 1 当前状态

- 构建系统：Zig build，已用 Zig `0.17.1` 验证。
- 支持目标：`x86_64-linux` 和 `aarch64-linux`（glibc 或 musl 均可；二进制使用
  原始系统调用，不链接 libc）。
- 产物：
  - `zig-out/bin/Lite_motion_demo` —— 起立 demo；
  - `zig-out/bin/lite3_loopback_test` —— 不需要机器人的传输层测试；
  - `zig-out/bin/lite3_hw_test` —— 分级实机测试工具（`stage0`..`stage6`、`homing`、`single-joint`；`stage5` 为四腿完整站立循环）；
  - `zig-out/lib/liblite3_motion_sdk.a` —— 可选的 C ABI 库；
  - `zig-out/include/` —— C ABI 库的头文件。
- 单元测试在构建主机上运行：`zig build test`。
- 上游 C++ SDK 及其头文件已不再包含在本仓库中。

## 2 MotionSDK 控制模型

**MotionSDK** 暴露五个关节级控制参数：

```text
pos_goal, vel_goal, kp, kd, torque_ff
```

SDK 向机器人发送关节命令时，底层控制器优先执行 SDK 命令并分发到 12 个关节。
最终关节命令为：

```text
T = kp * (pos_goal - pos_real) + kd * (vel_goal - vel_real) + torque_ff
```

电机驱动器把最终力矩命令转换为目标电流，并以 20 kHz 做闭环控制。

如果底层控制器超过约 1 秒没有收到 SDK 命令，它会收回控制权、进入阻尼保护
模式，随后清空关节命令。

<img src="./img/MotionControlFlow.png"/>

控制参数示例：

| 模式 | 示例 |
| :-- | :-- |
| 位置控制 | `pos_goal = 3.14, vel_goal = 0, kp = 30, kd = 0, torque_ff = 0` |
| 速度控制 | `pos_goal = 0, vel_goal = 5, kp = 0, kd = 1, torque_ff = 0` |
| 阻尼控制 | `pos_goal = 0, vel_goal = 0, kp = 0, kd = 1, torque_ff = 0` |
| 力矩控制 | `pos_goal = 0, vel_goal = 0, kp = 0, kd = 0, torque_ff = 3` |
| 零力矩控制 | `pos_goal = 0, vel_goal = 0, kp = 0, kd = 0, torque_ff = 0` |
| 混合控制 | `pos_goal = 3.14, vel_goal = 0, kp = 30, kd = 1, torque_ff = 1` |

## 3 仓库结构

```text
src/protocol.zig         通信类型、帧编解码、命令码
src/sdk.zig              Sender、Receiver、Timer（Linux 原始系统调用）
src/motion.zig           起立 demo 辅助函数的纯 Zig 移植
src/c_api.zig            C ABI 导出（Sender_*、Receiver_*、UDPSocket_* 等）
src/lite3_motion_sdk.zig 对外 Zig 模块
src/main.zig             起立 demo
src/loopback_test.zig    Linux 传输层测试，不需要机器人
src/hw_test.zig          分级实机验证工具（stage0..stage6、homing、single-joint）
src/tests.zig            协议与运动学的主机单元测试
include/lite3_motion_sdk.h C 伞形头文件（兼容旧 wrapper）
include/wrapped/*.h      C ABI 声明
tests/c_api_test.c       C ABI 测试程序
build.zig                Zig 构建脚本
build.zig.zon            Zig 包清单
img/                     README 图片
```

## 4 环境要求

- Zig `0.17.1`：

  ```bash
  zig version
  ```

- 与运行环境匹配的 Linux 目标：
  - 开发 PC：通常是 `x86_64`；
  - Lite3 运动主机：`aarch64`。
- 目标机不需要 SDK `.so`，也不需要 C/C++ 工具链。
- 可选 C ABI 需要 C 编译器、libc 和 pthread。Zig demo 仍然不链接 libc；只有
  `liblite3_motion_sdk.a` 使用 libc/pthread。

## 5 机器人网络配置

### 5.1 运动主机地址

通过 Wi-Fi 连接机器人时，先确认开发主机拿到的 IP：

- 网段为 `192.168.1.*` 时，运动主机通常是 `192.168.1.120`；
- 网段为 `192.168.2.*` 时，运动主机通常是 `192.168.2.1`。

通过网口连接时，运动主机通常是 `192.168.1.120`。

### 5.2 SSH 用户名和密码

绝影 Lite3 运动主机可能使用以下凭据之一：

| 用户名 | 密码 |
| :-- | :-- |
| `ysc` | `'`（单引号） |
| `user` | `123456` |
| `firefly` | `firefly` |

### 5.3 配置机器人数据上报目标

在运动主机上：

```bash
cd ~/jy_exe/conf
vim network.toml
```

典型内容：

```toml
ip = '192.168.1.102'  # 接收机器人状态数据的 IP
target_port = 43897
local_port = 43893
```

把 `ip` 设为：

- demo 运行在机器人运动主机上时，设为运动主机 IP（`192.168.1.120` 或
  `192.168.2.1`）；
- demo 运行在开发 PC 上时，设为开发 PC 的静态 IP。

`target_port` 必须保持 `43897`，`local_port` 必须保持 `43893`。这两个值已经
编译进 `src/protocol.zig`。

### 5.4 旧版运动程序中的机器人型号参数

在运动主机上检查 Deeprcs 版本：

```bash
cd ~/jy_exe/scripts
./stop.sh
./run.sh
```

<img src="./img/imgCheckVersion.png"/>

如果用户名是 `user` 且 **Deeprcs Version** 早于 **1.4.24(97)**，或用户名是
`firefly` 且 **Deeprcs Version** 早于 **1.4.21(94)**，检查 `name.toml`：

```bash
cd ~/jy_exe/conf
vim name.toml
```

把 `name = standard_1` 改为 `name = standard_2`。较新版本不需要修改。打印日志：

<img src="./img/newCheckVersion.png"/>

```bash
cd ~/jy_exe/scripts
./show_log.sh
```

修改配置后重启运动程序：

```bash
cd ~/jy_exe/scripts
sudo ./stop.sh
sudo ./restart.sh
```

## 6 构建

确保 `zig` 为 0.17：

```bash
zig build --summary all
zig build -Dtarget=x86_64-linux-gnu --summary all
zig build -Dtarget=aarch64-linux-gnu --summary all
```

构建优化版本：

```bash
zig build -Dtarget=aarch64-linux-gnu -Doptimize=ReleaseFast --summary all
```

产物位于 `zig-out/`：

```text
zig-out/bin/Lite_motion_demo
```

二进制是静态链接的。复制到目标机即可运行，不需要设置 `LD_LIBRARY_PATH`，也
不需要附带任何 `.so`。

运行主机单元测试（不需要 Linux 目标）：

```bash
zig build test --summary all
```

构建 C ABI 库、头文件和测试：

```bash
zig build c-test -Dtarget=x86_64-linux-gnu
```

安装产物：

```text
zig-out/lib/liblite3_motion_sdk.a
zig-out/include/lite3_motion_sdk.h
zig-out/include/wrapped/*.h
zig-out/bin/lite3_c_api_test
```

在 Linux 主机上运行 C 测试：

```bash
zig-out/bin/lite3_c_api_test
```

从 C 链接：

```bash
cc -std=c11 -I zig-out/include -I zig-out/include/wrapped \
   app.c zig-out/lib/liblite3_motion_sdk.a -lpthread -Wl,-z,noexecstack -o app
```

构建传输层测试（在任意 Linux 主机上运行）：

```bash
zig build loopback -Dtarget=x86_64-linux-gnu
zig-out/bin/lite3_loopback_test
```

构建分级实机测试工具（连接实机时先从只读的 `stage0` / `stage1` 开始，再逐步解锁）：

```bash
zig build hw-test -Dtarget=x86_64-linux-gnu
zig-out/bin/lite3_hw_test stage0
zig-out/bin/lite3_hw_test stage1
zig-out/bin/lite3_hw_test stage6 --dry-run
```

`homing` 和 `stage5` 在关节已校准（读数在限位内）时，会先用平滑轨迹（峰值速度约
≤0.8 rad/s）把机器人移到折叠的预归零姿态，再释放控制权发送 `0x31010c05`，避免起
始姿态差异大时归零过程甩动关节过快。读数未校准时跳过预平滑，直接执行归零。

在 macOS 上执行 `zig build` 会跳过仅限 Linux 的 demo 并打印警告；`zig build
test` 仍然可用。

## 7 协议

每个 UDP 数据报由 12 字节小端帧头和可选 payload 组成：

| 偏移 | 类型 | 含义 |
| :-- | :-- | :-- |
| 0 | `u32` | 命令码 |
| 4 | `u32` | 单值（`type = 0`）或 payload 长度（`type = 1`） |
| 8 | `u8` | 类型：`0` 单值，`1` 参数块 |
| 9 | 3 字节 | 消息计数；厂商始终发送 `0` |
| 12 | 字节 | payload |

本 SDK 使用的命令：

| 命令码 | 方向 | payload | 含义 |
| :-- | :-- | :-- | :-- |
| `0x0906` | 机器人 → 主机 | 336 字节 `RobotData` | 状态更新 |
| `0x111` | 主机 → 机器人 | 240 字节 `RobotCmd` | 关节命令 |
| `0x113` | 主机 → 机器人 | 无（单值 0） | 把控制权交还机器人 |
| `0x114` | 主机 → 机器人 | 无（单值 0） | SDK 获取控制权 |
| `0x31010c05` | 主机 → 机器人 | 无（单值 0） | 所有关节回到零位 |

端口：

- 主机在 UDP `43897` 接收状态（绑定 `0.0.0.0`）；
- 机器人在 UDP `43893` 接收命令；
- 默认机器人地址：`192.168.1.120`。

payload 就是原 SDK 的 C 结构体原始布局。`src/protocol.zig` 在编译期断言了
它们的大小和偏移：

```zig
RobotCmd  = 240 字节   （12 × JointCmd，每个 20 字节）
RobotData = 336 字节   （tick + imu + 12 × JointData + 12 × f64 接触力）
```

厂商的 `Sender::CmdDone` 在非零单值命令上有 bug：`Sender::SetCmd(code, value)`
传入空参数指针，但 `CmdDone` 仍然从中拷贝 `value` 字节导致段错误。本实现修复了
该问题，始终只发送 12 字节单值帧。

`controlGet(.robot)` 与厂商行为一致：先下发阻尼保护命令（12 个关节 `kd = 5.0`，
其余字段为 `0`），等待 2 秒后再发送 `0x113`（`type = 0`、`value = 0`）。

协议来自对厂商二进制的逆向，正式使用前请先在吊起的机器人上验证。

## 8 运行

通过构建步骤运行 demo：

```bash
zig build run -Dtarget=x86_64-linux-gnu
```

或把产物复制到目标机：

```bash
scp zig-out/bin/Lite_motion_demo <user>@<motion_host>:~/
ssh <user>@<motion_host> '~/Lite_motion_demo'
```

首次运行请保持机器人吊起。demo 会接管控制权，在几秒内把关节移动到起立姿态，
保持一段时间后交还控制权。

如需修改机器人地址，改 `Sender.init(ip, port)` 的两个参数：

```zig
var sender = try sdk.Sender.init("192.168.1.120", 43893);
```

## 9 通信检查与排查

MotionSDK 使用 UDP：

- 机器人状态数据在端口 `43897` 接收；
- SDK 命令发送到机器人运动主机的端口 `43893`。

建议检查：

1. 确认开发主机和运动主机在同一网段。
2. 从开发主机 ping 运动主机。
3. SSH 到运动主机，再 ping 开发主机静态 IP。
4. 使用虚拟机时，改为桥接网络并配置静态 IP。
5. 确认 `~/jy_exe/conf/network.toml` 指向 demo 所在主机。
6. 在 Linux 主机上运行 `zig-out/bin/lite3_loopback_test`，不接机器人验证传输层。
7. 检查命令发送时，先只发安全命令。如果机器人能回零，说明 SDK 到机器人的命令
   通路正常。

运动主机上的抓包示例：

```bash
# demo 运行在机器人运动主机上
sudo tcpdump -x port 43897 -i lo

# user 账户，demo 通过 Wi-Fi 运行在开发主机上
sudo tcpdump -x port 43897 -i p2p0

# user 账户，demo 通过网口运行在开发主机上
sudo tcpdump -x port 43897 -i eth1

# firefly 账户，demo 运行在开发主机上
sudo tcpdump -x port 43897 -i eth0
```

如果没有数据，检查机器人运动程序是否在运行：

```bash
top
```

必要时重启：

```bash
cd ~/jy_exe/scripts
sudo ./stop.sh
sudo ./restart.sh
```

## 10 API 速查

导入模块：

```zig
const sdk = @import("lite3_motion_sdk");
```

### 10.1 Sender

```zig
var sender = try sdk.Sender.init("192.168.1.120", 43893);
defer sender.deinit();

sender.sendCmd(&robot_cmd);                         // 0x111 + 240 字节 payload，位置会被限位 clip
sender.robotStateInit();                            // 关节回零并获取控制权
sender.allJointBackZero();                          // 0x31010c05
sender.controlGet(.robot);                          // 0x113，交还控制权
sender.controlGet(.sdk);                            // 0x114，获取控制权
sender.setCmd(code, value);                         // 任意单值命令
```

`robotStateInit()` 会阻塞约 7 秒；`controlGet(.robot)` 会先下发阻尼保护
（12 个关节 `kd = 5.0`）并阻塞约 2 秒后再交还控制权，与厂商库一致。

`sendCmd()`（以及 C 接口 `Sender_sendCmd`）会对 `kp != 0` 的关节把 `position`
目标 clip 到 Lite3 关节限位 `sdk.joint_pos_lower` / `sdk.joint_pos_upper`（HipX
`[-0.530, 0.530]`、HipY `[-3.500, 0.320]`、Knee `[0.349, 2.800]` rad，取自
Lite3_rl_deploy）。`kp == 0` 的关节（零力矩、纯阻尼、速度或纯力矩控制）以及增
益、速度和力矩原样下发，SDK 不做其他命令检查。`controlGet(.robot)` 的阻尼帧
不经过 clip，与厂商库逐字节一致。

限位 clip 默认开启，是每个 `Sender` 自己的设置项，厂商风格的调用方式保持不变：

```zig
sender.clip_joint_limits = false;                   // 位置目标原样下发
```

C 接口：`Sender_setJointLimitClip(sender, false)`。

### 10.2 Receiver

```zig
var receiver = try sdk.Receiver.init();             // 绑定 0.0.0.0:43897
defer receiver.deinit();

receiver.registerCallback(onUpdate, user_data);     // start() 前后、回调内部都可以注册
try receiver.start();

const state = receiver.getState();                  // 336 字节拷贝，无数据竞争
```

测试或自定义端口可使用 `Receiver.initOn(ip, port)` 和 `receiver.boundPort()`。

回调在接收线程上运行，收到 `0x0906` 时触发：

```zig
fn onUpdate(code: u32, user_data: ?*anyopaque) void { ... }
```

`registerCallback` 返回后，旧回调已不在执行，也不会再被调用，其 `user_data`
可以安全释放。

`getState()` 返回值而不是指针，每个控制周期都要重新读取。

接收 socket 遇到不可恢复的错误时，接收线程会输出
`Lite3 receive thread stopped: <errno>` 并退出；临时错误会重试。此时
`RobotData.tick` 不再增长。

### 10.3 Timer

```zig
var timer = try sdk.Timer.init(1);                  // 周期单位 ms（>= 1）
const start = timer.currentTime();

while (true) {
    timer.wait();                                   // 阻塞到下一个 tick
    const now = timer.intervalTime(start);
    _ = now;
}
```

`wait()` 使用 `CLOCK_MONOTONIC` 绝对时间休眠，并一次性清掉错过的周期（与 Linux
`timerfd` 一致），`robotStateInit()` 等长阻塞调用后不会出现补发爆发。

### 10.4 类型

- `RobotCmd` 包含 12 个 `JointCmd`（提供 `flLeg()` / `frLeg()` / `hlLeg()` / `hrLeg()`）。
- `JointCmd` 字段：`position`、`velocity`、`torque`、`kp`、`kd`。
- `RobotData` 包含 `tick`、`imu`、`joint_data`、`contact_force`。
- 腿顺序：`FL`、`FR`、`HL`、`HR`。
- 每条腿的关节顺序：`HipX`、`HipY`、`Knee`。
- `ImuData` 提供 `buffer_float` 以及 `angleRoll()` / `anglePitch()` /
  `angleYaw()`、`angularVelocity*()`、`accX()` / `accY()` / `accZ()`。

### 10.5 运动辅助函数

```zig
sdk.getInitData(state.joint_data, time);
sdk.preStandUp(&cmd, time, &state);
sdk.standUp(&cmd, time, &state);
sdk.cubicSpline(init_pos, init_vel, goal_pos, goal_vel,
                run_time, cycle_time, total_time,
                &pos, &next, &next2);
```

## 11 Demo 流程

<img src="./img/demoFlow.png"/>

demo 的流程：

1. 创建 `Sender`、`Receiver` 和 `Timer`。
2. 注册接收回调，用于检测机器人状态更新（`0x0906`）。
3. 启动接收线程并初始化 1 ms 定时器。
4. 调用 `robotStateInit()` 让关节回零并获取控制权。
5. 用 `getInitData()` 记录初始关节数据。
6. 用 `preStandUp()` 和 `standUp()` 生成命令。
7. 只有在收到新的机器人数据后才发送命令。
8. 用 `controlGet(.robot)` 交还控制权。

## 12 在其他 Zig 包中使用

`build.zig.zon`：

```zig
.{
    .name = .my_lite3_app,
    .version = "0.1.0",
    .fingerprint = 0x0000000000000000, // 替换为 `zig build` 建议的值。
    .minimum_zig_version = "0.17.1",
    .dependencies = .{
        .lite3_motion_sdk = .{
            .path = "../Lite3_MotionSDK_Zig",
        },
    },
    .paths = .{ "build.zig", "build.zig.zon", "src" },
}
```

`build.zig`：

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

没有运行时库需要复制，也不需要配置 runpath。

## 13 C API

C ABI 与旧的手写 wrapper 保持一致，但完全由 Zig 实现。产物是
`liblite3_motion_sdk.a`，不涉及 C++ 源码或 wrapper `.so`。`include/` 下恢复了
旧接口名：`Sender_create`、`Sender_sendCmd`、`Receiver_startWork`、
`Receiver_getState`、`DRTimer_*`、`Command_*`、`UDPSocket_*`、`UDPServer_*`，
以及 `preStandUp`、`standUp`、`getInitData`、`cubicSpline`、`swingToAngle`。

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

编译：

```bash
cc -std=c11 -I zig-out/include -I zig-out/include/wrapped \
   main.c zig-out/lib/liblite3_motion_sdk.a -lpthread -Wl,-z,noexecstack -o main
```

C 库会链接 libc 和 pthread，因为 `Receiver` 和 `UDPSocket` 使用线程。Zig demo
不使用，仍然是静态、无 libc 的二进制。

C ABI 说明：

- 句柄是不透明的 `void*`/结构体指针，由对应的 `*_destroy` 释放。
- `Receiver_create` 会启动接收线程，与旧厂商 wrapper 一致；`Receiver_startWork`
  是幂等的。
- `Receiver_getState` 返回内部状态的指针，每次收到 `0x0906` 都会实时更新，
  因此像原版 `main.c` 一样在循环前调用一次并持续解引用即可。通过该指针读取
  可能混合两帧数据；需要一致快照时用 `Receiver_copyState(handle, &out)`。
- `Receiver_registerCallback` 和 `UDPSocket` 回调设置函数与接收线程同步：回调在
  接收线程上执行，设置函数返回后旧回调已不在执行。
- `Sender_setJointLimitClip(handle, enabled)` 开启（默认）或关闭
  `Sender_sendCmd` 的关节限位 clip。
- `UDPSocket_Create(fd, ...)` 传入 `fd >= 0` 时只借用该 socket，
  `UDPSocket_Destroy` 不会关闭它；传 `fd < 0` 时创建的 socket 会被关闭。
  `use_connect` 仅为兼容保留，不起作用。
- `Command_CreateWithParameters` 只保存调用者的指针，不拷贝，与旧 wrapper 一致；
  缓冲区需要在 `Command_Destroy` 之前保持有效。
- `DRTimer_interrupt` 阻塞到下一个 tick 并返回 `false`（定时器未初始化时返回
  `true`），与厂商定时器的循环模式一致。
- `kDegree2Radian` 在 `motionexample.h` 中是 `static const`，且头文件带有
  include guard，多个 C 文件包含不会产生重复定义。
- C API 支持数字 IPv4 或主机名（`getaddrinfo`）；纯 Zig 的 `Sender.init` 只接受
  数字 IPv4 字符串。
- Zig 目标文件没有 `.note.GNU-stack` 段。用非 Zig 编译器链接时加上
  `-Wl,-z,noexecstack`，把栈标记为非可执行并消除链接器警告。

## 14 其他说明

1. Lite3 运动主机是 ARM/aarch64。给机器人构建时使用
   `-Dtarget=aarch64-linux-gnu`。
2. Wi-Fi 延迟和丢包会影响高频控制，控制实验优先使用网口。
3. 本仓库的协议是从厂商二进制逆向出来的，云深处不提供支持；固件升级可能改变
   协议。
4. 官方 `main.cpp` 里的 `Sender::SendCmd` 默认是注释掉的。本 demo 在收到第一个
   `0x0906` 状态包后会真正下发命令；如需“只计算、不发送”的干跑模式，请注释掉
   `src/main.zig` 中的 `sender.sendCmd(...)`。
