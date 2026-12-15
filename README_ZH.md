# 绝影 Lite3 Motion SDK（官方 `.so`，Zig 0.17）

[English](./README.md)

<img src="./img/testFlow.png"/>

这是云深处（DeepRobotics）绝影 Lite3 Motion SDK 官方动态库的 Zig 绑定。

本分支**只链接官方的** `libdeeprobotics_legged_sdk_{x86_64,aarch64}.so`。旧版本
里手写的 C ABI wrapper（`libdeeprobotics_legged_wrapped_sdk_*.so`）已经删除。
Zig 侧通过 Itanium C++ ABI 的符号名直接调用厂商的 C++ 方法，不需要 C++ 编译
器，也不需要 wrapper 源码。

同一仓库的 `pure-zig` 分支更进一步，直接用 Zig 实现 UDP 协议，连官方 `.so`
也不需要。

> **上游状态：** 云深处现在推荐使用
> [rl_training](https://github.com/DeepRoboticsLab/rl_training) 和
> [Lite3_rl_deploy](https://github.com/DeepRoboticsLab/Lite3_rl_deploy)。
> 本仓库仍然是旧版 MotionSDK 的 Zig 绑定。

> **安全提示：** 关节级控制可能让机器人意外运动。首次运行请把机器人吊在测试
> 架上，人员保持 5 m 以上距离，先确认通信正常，并随时准备急停或在机器人上
> 停止 `jy_exe`。

## 1 当前状态

- 构建系统：Zig build，已用 Zig `0.17.1` 验证。
- 支持目标：`x86_64-linux-gnu` 和 `aarch64-linux-gnu`。官方库基于 glibc，
  因此目标 ABI 必须是 `gnu`。
- 产物：
  - `zig-out/bin/Lite_motion_demo` —— 起立 demo；
  - `zig-out/bin/lite3_loopback_test` —— 不需要机器人的绑定测试；
  - `zig-out/lib/libdeeprobotics_legged_sdk_<arch>.so` —— 官方动态库。
- 数据类型和运动辅助函数的主机单元测试：`zig build test`。
- 没有 wrapper `.so`、没有 C/C++ 源码、没有 `translate-c`、没有 Eigen。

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
src/types.zig            厂商 ABI 使用的 RobotCmd / RobotData 布局
src/vendor.zig           直接 C++ ABI 绑定：Sender 和 Receiver
src/timer.zig           单调 1 kHz 定时器（纯 Zig）
src/motion.zig           起立辅助函数（纯 Zig 移植）
src/lite3_motion_sdk.zig 对外 Zig 模块
src/main.zig             起立 demo
src/loopback_test.zig    Linux 绑定测试，不需要机器人
src/tests.zig            布局与运动学的主机单元测试
lib/libdeeprobotics_legged_sdk_x86_64.so
lib/libdeeprobotics_legged_sdk_aarch64.so
build.zig
build.zig.zon
img/                     README 图片
```

## 4 环境要求

- Zig `0.17.1`：

  ```bash
  zig version
  ```

- 与官方库匹配的 Linux 目标：
  - 开发 PC：通常是 `x86_64`；
  - Lite3 运动主机：`aarch64`。
- 运行时需要 glibc 和 `libstdc++.so.6`。官方 `.so` 本身依赖它们，因此能跑
  DeepRobotics 官方 demo 的系统就能跑本版本。
- 构建时不需要 C++ 编译器、SDK 头文件或 wrapper 库。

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

安装产物：

```text
zig-out/bin/Lite_motion_demo
zig-out/lib/libdeeprobotics_legged_sdk_<arch>.so
```

可执行文件带有 `$ORIGIN/../lib` runpath，因此整体复制 `zig-out` 后 `bin/` 和
`lib/` 的相对布局可以直接工作。官方 `.so` 是运行时依赖，没有额外的 wrapper
库需要安装。

运行主机单元测试：

```bash
zig build test --summary all
```

构建并运行绑定测试（在任意 Linux 主机上）：

```bash
zig build loopback -Dtarget=x86_64-linux-gnu
zig-out/bin/lite3_loopback_test
```

loopback 测试会检查：

- 厂商 `Sender::SendCmd` 生成的帧；
- 厂商的零长度控制命令；
- `Receiver` 构造、状态解析和 `GetState`；
- 1 kHz 定时器。

在 macOS 上执行 `zig build` 会跳过仅限 Linux 的产物并打印警告；`zig build
test` 仍然可用。

## 7 厂商绑定是怎么做的

`libdeeprobotics_legged_sdk_*.so` 只导出 C++ 符号。`src/vendor.zig` 按 Itanium
ABI 符号名声明方法，例如：

```zig
extern fn @"_ZN6Sender7SendCmdER8RobotCmd"(self: *anyopaque, cmd: *const RobotCmd) void;
extern fn @"_ZN8Receiver8GetStateEv"(self: *anyopaque) *const RobotData;
```

对象在按 16 字节对齐的字节缓冲区里构造，大小和字段偏移来自随仓库发布的官方
二进制：

| 对象 | 大小 | 说明 |
| :-- | :-- | :-- |
| `Sender` | 248 字节 | 偏移 0 是 `RobotCmd`，偏移 240 是 `UDPSocket*` |
| `Receiver` | 368 字节 | 偏移 0 是 `RobotData`，偏移 336 是 `std::function` 回调 |
| `UDPSocket` | 104 字节 | 偏移 12 是 `sockaddr_in`，偏移 32 是 fd |

绑定层处理的厂商怪癖：

1. 默认构造函数 `Sender()` 连接的是 `192.168.1.120:43897`，而官方 demo 的
   双参数构造函数用的是 `43893`。构造双参数版本需要 libstdc++ 的
   `std::string`，因此绑定层使用默认构造函数，改写 `UDPSocket::address` 后
   重新 `connect()` 到请求的地址。
2. 官方库里的 `Sender::SetCmd(code, value)` 是坏的：`value` 非零时 `CmdDone`
   会从空指针拷贝并崩溃。本绑定不暴露 `SetCmd`。
3. 零长度命令（`0x113`、`0x114`、`0x31010c05`）由厂商发送为单值帧
   （`type = 0`、`value = 0`、共 12 字节），不是空参数帧。
4. `Receiver` 的构造函数已经启动接收线程并绑定 `0.0.0.0:43897`，不要再调用
   `StartWork()`。
5. 注册回调需要 `std::function<void(int)>`，没有 libstdc++ 内部实现无法构造。
   demo 改为轮询 IMU 时间戳；`Receiver.snapshot()` 在拷贝期间 `tick` 变化时
   会自动重试。

随仓库发布的 x86_64 和 aarch64 动态库与当前上游 `main` 分支的 SHA-256 完全
一致，因此这些 ABI 常量仍然有效。DeepRobotics 发布新 SDK 时需要重新核对。

## 8 运行

通过构建步骤运行 demo：

```bash
zig build run -Dtarget=x86_64-linux-gnu
```

或把安装好的 `bin/` 和 `lib/` 复制到目标机：

```bash
scp -r zig-out <user>@<motion_host>:~/lite3-sdk
ssh <user>@<motion_host> '~/lite3-sdk/bin/Lite_motion_demo'
```

首次运行请保持机器人吊起。demo 会接管控制权，在几秒内把关节移动到起立姿态，
保持一段时间后交还控制权。

如需修改机器人地址：

```zig
var sender: sdk.Sender = undefined;
try sender.init("192.168.1.120", 43893);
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
6. 在 Linux 主机上运行 `zig-out/bin/lite3_loopback_test`，不接机器人验证绑定。
7. 检查命令发送时，先只发安全命令。

运动主体上的抓包示例：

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
var sender: sdk.Sender = undefined;
try sender.init("192.168.1.120", 43893);
defer sender.deinit();

sender.sendCmd(&robot_cmd);          // 240 字节 RobotCmd
sender.robotStateInit();             // 关节回零并获取控制权（阻塞 7 秒）
sender.allJointBackZero();           // 0x31010c05
sender.controlGet(.robot);           // 交还控制权（阻塞 2 秒）
sender.controlGet(.sdk);             // 获取控制权
```

`robotStateInit()` 会阻塞约 7 秒，`controlGet(.robot)` 会阻塞约 2 秒，与官方库
一致。

### 10.2 Receiver

```zig
var receiver: sdk.Receiver = undefined;
receiver.init();                     // 启动线程并绑定 0.0.0.0:43897

const state_ptr = receiver.getState();   // 厂商持有的指针
const copy = receiver.snapshot();        // 重试拷贝，tick 变化时不会撕裂
```

没有回调 API：没有 libstdc++ 内部实现无法构造 `std::function`。检测状态更新
请像 demo 一样轮询 IMU 时间戳或 `tick`。

### 10.3 Timer

```zig
var timer = try sdk.Timer.init(1);   // 周期单位 ms（>= 1）
const start = timer.currentTime();

while (true) {
    timer.wait();                    // 阻塞到下一个 tick
    const now = timer.intervalTime(start);
    _ = now;
}
```

### 10.4 类型

- `RobotCmd` 包含 12 个 `JointCmd`。
- `JointCmd` 字段：`position`、`velocity`、`torque`、`kp`、`kd`。
- `RobotData` 包含 `tick`、`imu`、`joint_data`、`contact_force`。
- 腿顺序：`FL`、`FR`、`HL`、`HR`。
- 每条腿的关节顺序：`HipX`、`HipY`、`Knee`。
- `ImuData.buffer_float`：角度、角速度、加速度（9 个 float）。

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

1. 构造 `Receiver`；厂商线程启动并绑定 `43897`。
2. 构造 `Sender` 并连接到运动主机。
3. 启动 1 ms 定时器。
4. 调用 `robotStateInit()` 让关节回零并获取控制权。
5. 用 `getInitData()` 记录初始关节数据。
6. 用 `preStandUp()` 和 `standUp()` 生成命令。
7. 只有在看到机器人状态更新后才发送命令。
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

    // 把匹配架构的官方库安装到可执行文件旁边。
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

模块已经带有 `$ORIGIN/../lib` runpath。保持可执行文件在 `zig-out/bin`，官方
`.so` 在 `zig-out/lib` 即可。

## 13 其他说明

1. Lite3 运动主机是 ARM/aarch64。给机器人构建时使用
   `-Dtarget=aarch64-linux-gnu`。
2. Wi-Fi 延迟和丢包会影响高频控制，控制实验优先使用网口。
3. `src/vendor.zig` 依赖当前厂商 ABI（符号名、对象大小和偏移）。DeepRobotics
   发布新 SDK 时可能需要更新这些常量。
4. 与 `pure-zig` 分支不同，本版本仍然需要官方 `.so` 及其 glibc/libstdc++
   运行时。
5. 官方 `main.cpp` 里的 `Sender::SendCmd` 默认是注释掉的。本 demo 在收到第一个
   状态包后启用它，因此起立流程会真正执行。若要匹配官方 demo 的“只计算、不发
   送”默认行为，请注释掉 `src/main.zig` 中的 `sendCmd` 调用。
