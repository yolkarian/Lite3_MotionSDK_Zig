# 绝影 Lite3 运动控制 SDK（Zig 0.17）

[English](./README.md)

<img src="./img/testFlow.png"/>

本仓库是 DeepRobotics 绝影 Lite3 MotionSDK C 包装接口的 Zig 0.17 适配版本。
当前会构建：

- C 示例程序：`Lite_motion_demo`，入口为 `main.c`；
- Zig 示例程序：`Lite_motion_demo_zig`，入口为 `main.zig`；
- 示例动作静态库：`libLite_motion_demo_lib.a`，来源于 `src/motionexample.cpp`；
- 可被本包或其他 Zig build 包直接导入的 Zig 模块。

> **安全提醒：** 关节级控制可能导致机器人突然运动。调试时请把机器人悬挂在调试架上，人员距离至少 5 米；先确认通信正常和指令数值安全，并确保可以随时急停或在运动主机上停止 `jy_exe`。

## 目录

1. [当前状态](#1-当前状态)
2. [MotionSDK 控制模型](#2-motionsdk-控制模型)
3. [仓库结构](#3-仓库结构)
4. [环境要求](#4-环境要求)
5. [机器人网络配置](#5-机器人网络配置)
6. [使用 Zig 0.17 构建](#6-使用-zig-017-构建)
7. [作为另一个 Zig 包的依赖](#7-作为另一个-zig-包的依赖)
8. [运行](#8-运行)
9. [通信检查与问题排查](#9-通信检查与问题排查)
10. [API 速查](#10-api-速查)
11. [示例流程](#11-示例流程)
12. [其他注意事项](#12-其他注意事项)

## 1 当前状态

- 构建系统：Zig build system，已使用 Zig `0.17.1` 验证。
- 支持构建目标：`x86_64-linux-gnu` 和 `aarch64-linux-gnu`。
- 仓库内置 SDK 动态库：
  - `lib/libdeeprobotics_legged_sdk_x86_64.so`
  - `lib/libdeeprobotics_legged_wrapped_sdk_x86_64.so`
  - `lib/libdeeprobotics_legged_sdk_aarch64.so`
  - `lib/libdeeprobotics_legged_wrapped_sdk_aarch64.so`
- 本分支不再使用旧的 CMake / `main.cpp` 工作流，请使用 `zig build`。

导出的 Zig 模块：

| 模块 | 用途 |
| :-- | :-- |
| `lite3_motion_sdk` | 推荐用于纯 Zig 开发的模块。它把 SDK wrapper 和示例动作头文件一起 translate-c，因此 `RobotCmd` / `RobotData` 是同一套类型。 |
| `motion_sdk` | 只包含 raw wrapped SDK C API。如果不需要示例动作函数，建议使用它。 |
| `motionexample` | raw 示例动作 C API。为兼容旧示例保留；和 `motion_sdk` 一起使用时，重复翻译的 C 类型可能需要指针转换。 |
| `Lite3_MotionSDK` | raw SDK 模块的旧名称别名。 |

从原始 README 保留的上游 SDK 更新记录：

- `V1.0`（2023-03-31）：首次发布。
- `V1.1`（2023-05-16）：`received.h` 中添加 `RegisterCallBack`；示例打印数据由关节力矩改为 IMU 角加速度。
- `V1.2`（2024-01-25）：添加 `OnMessageUpdate(uint32_t code)` / `is_message_updated_`；建议仅在收到机器人状态更新指令 `0x0906` 后下发控制指令。

## 2 MotionSDK 控制模型

**MotionSDK** 提供关节级 5 个控制参数：

```text
pos_goal, vel_goal, kp, kd, torque_ff
```

当 SDK 有指令下发时，底层控制器会优先执行 SDK 控制指令，并将指令分发给 12 个关节。关节目标力计算式为：

```text
T = kp * (pos_goal - pos_real) + kd * (vel_goal - vel_real) + torque_ff
```

驱动器端会将最终关节目标力转化成期望电流，并以 20 kHz 频率进行闭环控制。

当底层控制器超过约 1 秒没有收到 SDK 指令时，会拿回控制权，进入阻尼保护模式，并在一段时间后清空关节指令。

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
build.zig                         Zig 0.17 构建脚本
build.zig.zon                     Zig 包清单
main.c                            C 示例
main.zig                          Zig 示例
include/lite3_motion_sdk.h        推荐 Zig 模块使用的组合头文件
include/wrapped.h                 Zig translate-c 使用的 C wrapper 总头文件
include/wrapped/*.h               C wrapper API 头文件
include/motionexample.h           示例动作辅助 API
src/motionexample.cpp             站立示例动作实现
lib/*.so                          预编译 DeepRobotics SDK 动态库
lib/eigen3                        motionexample.cpp 使用的 Eigen 头文件
URDF                              机器人模型文件
```

## 4 环境要求

- Linux 开发主机或机器人运动主机。
- Zig `0.17.1`。请确保你使用的 Zig 0.17 可执行文件已加入 `PATH`，或在命令中显式调用它。

  ```bash
  zig version
  ```

  期望输出：

  ```text
  0.17.1
  ```

- 构建目标需要和实际运行机器的架构一致：
  - 开发 PC 通常为 `x86_64`；
  - Lite3 运动主机通常为 `aarch64`。
- 运行时需要能找到 `lib/` 中对应架构的 `.so` 动态库。

## 5 机器人网络配置

### 5.1 确定运动主机地址

如果通过 Wi-Fi 连接，请查看开发主机拿到的 IP：

- 如果网段是 `192.168.1.*`，运动主机通常是 `192.168.1.120`；
- 如果网段是 `192.168.2.*`，运动主机通常是 `192.168.2.1`。

如果通过背部网口连接，运动主机通常是 `192.168.1.120`。

### 5.2 确定 SSH 用户名和密码

绝影 Lite3 运动主机可能使用以下任意一组账号：

| 用户名 | 密码 |
| :-- | :-- |
| `ysc` | `'`（英文单引号） |
| `user` | `123456` |
| `firefly` | `firefly` |

尝试登录：

```bash
ssh <username>@<motion_host_ip>
```

### 5.3 配置机器人数据上报目标

在运动主机上执行：

```bash
cd ~/jy_exe/conf
vim network.toml
```

典型内容：

```toml
ip = '192.168.1.102'  # 接收机器人状态数据的 IP 地址
target_port = 43897
local_port = 43893
```

将 `ip` 设置为：

- 如果 SDK 程序运行在机器人运动主机上，设置为运动主机 IP：`192.168.1.120` 或 `192.168.2.1`；
- 如果 SDK 程序运行在开发 PC 上，设置为开发 PC 的静态 IP：`192.168.1.xxx` 或 `192.168.2.xxx`。

### 5.4 旧版本运动程序的型号参数配置

原始 README 中这部分对旧版机器人软件仍然有用，因此保留。

在运动主机上检查 Deeprcs 版本：

```bash
cd ~/jy_exe/scripts
./stop.sh
./run.sh
```

<img src="./img/imgCheckVersion.png"/>

如果用户名为 `user` 且 **Deeprcs Version** 早于 **1.4.24(97)**，或者用户名为 `firefly` 且 **Deeprcs Version** 早于 **1.4.21(94)**，请检查 `name.toml`：

```bash
cd ~/jy_exe/conf
vim name.toml
```

如果内容为：

```toml
name = standard_1
```

请改为：

```toml
name = standard_2
```

如果终端显示新版版本界面，则无需修改 `name.toml`。如需打印日志：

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

### 5.5 必要时配置 SDK 下发目标

当前示例默认使用：

```c
SenderHandle send_cmd = Sender_create();
```

`Sender_create()` 会使用 wrapped SDK 内部默认的目标地址。如果你的机器人运动主机 IP 或端口不是默认值，请把示例改为：

```c
SenderHandle send_cmd = Sender_createWithIpPort("192.168.1.120", 43893);
```

Zig 示例也可以调用翻译后的同名 C 函数。

## 6 使用 Zig 0.17 构建

假设 Zig 0.17 可以通过 `zig` 命令调用：

```bash
zig build --summary all
```

默认目标为当前主机目标。也可以使用 Zig 标准 `-Dtarget` 选项：

```bash
zig build -Dtarget=x86_64-linux-gnu --summary all
zig build -Dtarget=aarch64-linux-gnu --summary all
```

旧的快捷选项仍然支持：

```bash
zig build -Dplatform=x86_64 --summary all
zig build -Dplatform=aarch64 --summary all
```

构建优化版本：

```bash
zig build -Doptimize=ReleaseFast --summary all
zig build -Dtarget=aarch64-linux-gnu -Doptimize=ReleaseFast --summary all
```

构建产物安装到 `zig-out/`：

```text
zig-out/bin/Lite_motion_demo
zig-out/bin/Lite_motion_demo_zig
zig-out/lib/libLite_motion_demo_lib.a
```

如果需要同时保留 x86_64 和 aarch64 产物，请使用不同 prefix：

```bash
zig build -Dtarget=x86_64-linux-gnu --prefix zig-out-x86_64
zig build -Dtarget=aarch64-linux-gnu --prefix zig-out-aarch64
```

## 7 作为另一个 Zig 包的依赖

本仓库包含 `build.zig.zon`，可以被另一个 Zig build 包直接依赖，不需要 CMake。
推荐用于纯 Zig 开发的模块是 `lite3_motion_sdk`。

**运行时动态库不会因为导入模块而自动安装。** 在 consumer 包里使用 `dep.module("lite3_motion_sdk")` 只会让 SDK 参与编译和链接，不会自动把本仓库内置的 DeepRobotics `.so` 文件复制到 consumer 的安装目录。如果 consumer 希望得到自包含的 `zig-out` 目录，还需要显式安装 `lite3_dep.namedLazyPath("runtime_libs")`。

消费者项目的 `build.zig.zon` 本地路径依赖示例：

```zig
.{
    .name = .my_lite3_app,
    .version = "0.1.0",
    .fingerprint = 0x0000000000000000, // 替换为 `zig build` 提示的值。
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

消费者项目的 `build.zig` 示例：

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

    // 重要：Zig 不会因为 import 了某个依赖模块，就自动安装该依赖的
    // 运行时动态库。这一段会把当前 target 对应的 DeepRobotics .so
    // 文件复制到 zig-out/lib。
    b.installDirectory(.{
        .source_dir = lite3_dep.namedLazyPath("runtime_libs"),
        .install_dir = .lib,
        .install_subdir = "",
    });
}
```

`lite3_motion_sdk` 模块会给 ELF 可执行文件添加 `$ORIGIN/../lib` runpath。配合上面的 `installDirectory`，安装在 `zig-out/bin` 中的可执行文件可以直接找到 `zig-out/lib` 中复制出的动态库，无需设置 `LD_LIBRARY_PATH`。

Zig 代码示例：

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

运行时，最终可执行文件仍然需要匹配架构的 DeepRobotics 动态库。上面的 consumer 构建示例会把它们安装到 `zig-out/lib`；如果你使用自定义部署布局，请把同一组 `.so` 复制到可执行文件期望的库目录，或手动设置 `LD_LIBRARY_PATH`。

## 8 运行

默认构建会把匹配架构的 DeepRobotics SDK 动态库复制到 `zig-out/lib`，并且可执行文件包含 `$ORIGIN/../lib` runpath。

通过构建步骤运行 C 示例：

```bash
zig build run
```

或者直接运行安装后的产物：

```bash
zig-out/bin/Lite_motion_demo
zig-out/bin/Lite_motion_demo_zig
```

如果部署文件时使用了其他目录布局，请保持可执行文件位于 `bin/` 且 `.so` 位于同级 `lib/`，或者手动设置 `LD_LIBRARY_PATH`。

如果是交叉编译的 `aarch64` 产物，需要把可执行文件和匹配的 `lib/*aarch64.so` 拷贝到 ARM 主机上，并在目标机器上设置 `LD_LIBRARY_PATH`。

> C 示例默认保留 `Sender_sendCmd(send_cmd, &robot_joint_cmd);` 注释，因此更适合作为通信检查入口。Zig 示例当前会在收到机器人数据更新后发送控制指令；在真实机器人上运行前必须确认通信和控制指令安全。

## 9 通信检查与问题排查

MotionSDK 使用 UDP：

- 机器人状态数据接收端口：`43897`；
- SDK 向运动主机下发指令端口：`43893`。

建议按以下步骤检查：

1. 确认开发主机和运动主机在同一网段。
2. 在开发主机上 ping 运动主机。
3. SSH 登录运动主机后，从运动主机 ping 开发主机静态 IP。
4. 如果使用虚拟机，建议使用桥接网络并配置静态 IP。
5. 确认 `~/jy_exe/conf/network.toml` 中的 `ip` 指向 SDK 可执行文件实际运行的主机。
6. 在 SDK 中打印 IMU 或关节数据，确认是否收到状态包。部分上游示例在没有收到数据时会打印 `No data from the robot was received!!!!!!`。
7. 检查指令下发时，先运行安全指令。如果机器人能够回零，说明 SDK 到机器人方向的指令通信正常。

可在运动主机上抓包：

```bash
# SDK 运行在机器人运动主机上
sudo tcpdump -x port 43897 -i lo

# user 账号，SDK 运行在开发主机，开发主机通过 Wi-Fi 连接
sudo tcpdump -x port 43897 -i p2p0

# user 账号，SDK 运行在开发主机，开发主机通过背部网口连接
sudo tcpdump -x port 43897 -i eth1

# firefly 账号，SDK 运行在开发主机
sudo tcpdump -x port 43897 -i eth0
```

如果没有数据上报，检查机器人运动程序是否在运行：

```bash
top
```

必要时重启运动程序：

```bash
cd ~/jy_exe/scripts
sudo ./stop.sh
sudo ./restart.sh
```

确认通信正常且控制指令安全后，可以在 `main.c` 中取消下面这行的注释以启用真实指令下发：

```c
Sender_sendCmd(send_cmd, &robot_joint_cmd);
```

## 10 API 速查

### 10.1 Sender

来自 `include/wrapped/sender.h`：

```c
SenderHandle Sender_create(void);
SenderHandle Sender_createWithIpPort(const char *ip, uint16_t port);
void Sender_destroy(SenderHandle handle);
void Sender_robotStateInit(SenderHandle handle);
void Sender_sendCmd(SenderHandle handle, const RobotCmd *robot_cmd);
void Sender_controlGet(SenderHandle handle, uint32_t mode); // ROBOT or SDK
```

### 10.2 Receiver

来自 `include/wrapped/receiver.h`：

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

示例中把指令 `0x0906` 视为机器人状态数据更新通知。

### 10.3 Timer

来自 `include/wrapped/dr_timer.h`：

```c
DRTimerHandle *DRTimer_create(void);
void DRTimer_destroy(DRTimerHandle *timer);
void DRTimer_init(DRTimerHandle *timer, int ms);
bool DRTimer_interrupt(DRTimerHandle *timer);
double DRTimer_getCurrentTime(DRTimerHandle *timer);
double DRTimer_getIntervalTime(DRTimerHandle *timer, double start_time);
```

### 10.4 机器人数据与控制指令结构

来自 `include/wrapped/robot_types.h`：

- `RobotData` 包含 `tick`、`imu`、`joint_data` 和 `contact_force`。
- `RobotCmd` 包含 12 个 `JointCmd`。
- 腿顺序：`FL`、`FR`、`HL`、`HR`。
- 每条腿关节顺序：`HipX`、`HipY`、`Knee`。
- `JointCmd` 字段：`position`、`velocity`、`torque`、`kp`、`kd`。

### 10.5 示例动作辅助函数

来自 `include/motionexample.h`：

```c
void getInitData(LegData data, double time);
void preStandUp(RobotCmd *cmd, double time, const RobotData *data_state);
void standUp(RobotCmd *cmd, double time, const RobotData *data_state);
```

### 10.6 Zig 使用方式

推荐导入：

```zig
const sdk = @import("lite3_motion_sdk");
```

因为 `lite3_motion_sdk` 会把 `wrapped.h` 和 `motionexample.h` 一起 translate-c，`preStandUp()`、`Sender_sendCmd()` 等函数使用的是同一套 `RobotCmd` / `RobotData` 类型。

兼容旧示例的导入方式仍然可用：

```zig
const motion_sdk = @import("motion_sdk");
const motionexample = @import("motionexample");
```

当同时使用这两个 raw 模块时，translate-c 会产生重复 C 类型，跨模块传递指针时可能需要指针转换。

## 11 示例流程

<img src="./img/demoFlow.png"/>

示例程序流程：

1. 创建 `Sender`、`Receiver` 和 `DRTimer`。
2. 注册 receiver 回调，用于检测机器人状态更新指令 `0x0906`。
3. 启动 receiver，并初始化 1 ms 控制定时器。
4. 调用 `Sender_robotStateInit()` 使关节回零并获取控制权。
5. 使用 `getInitData()` 记录初始关节数据。
6. 使用 `preStandUp()` 和 `standUp()` 生成控制指令。
7. 仅在收到新的机器人数据后发送控制指令。
8. 使用 `Sender_controlGet(send_cmd, ROBOT)` 归还控制权。

## 12 其他注意事项

1. Lite3 运动主机是 ARM/aarch64 架构，在运动主机上运行时请使用 `-Dtarget=aarch64-linux-gnu` 或 `-Dplatform=aarch64` 构建。
2. Wi-Fi 延迟和丢包会影响高频控制器，控制实验建议优先使用有线网络。
3. `lib/eigen3` 是 vendored 第三方代码，其上游文档保持原样，不随本仓库文档一起改写。
