# 6766 · 2027 起始工程

6766 队的 FRC 2027 机器人起始工程，基于 Java 25 与 WPILib Commands v3。这是一套轮式底盘（swerve）控制代码，覆盖底盘遥控与驾驶辅助、自动轨迹跟随、AprilTag 多相机定位，以及一台由上层状态机调度的电梯。实车、SIM 与 REPLAY 共用控制代码。

## 快速启动

准备：安装 JDK 25 与 WPILib（首次环境搭建见 [工作区搭建](docs/guidance/workspace-setup.md)）。

Windows PowerShell 把 `./gradlew` 换成 `.\gradlew.bat`。构建：

```sh
./gradlew build
```

启动交互仿真（起点 2,2,0）：

<details>
<summary>各平台启动命令</summary>

macOS：

```sh
HALSIM_EXTENSIONS="$PWD/build/jni/release/libhalsim_ds_socket.dylib" ./gradlew run -Dfrc.sim.pose=2,2,0
```

Linux：

```sh
HALSIM_EXTENSIONS="$PWD/build/jni/release/libhalsim_ds_socket.so" ./gradlew run -Dfrc.sim.pose=2,2,0
```

Windows PowerShell：

```powershell
$env:HALSIM_EXTENSIONS = "$PWD\build\jni\release\halsim_ds_socket.dll"
.\gradlew.bat run "-Dfrc.sim.pose=2,2,0"
```

</details>

`run` 是持续进程，启动后：

1. FIRST DS 连接 `127.0.0.1`，选 `straight` 或 `arc` 自动选项，使能 Autonomous（跑自动不需要手柄）。
2. AdvantageScope 连接 `localhost`，在数据树查看 `/AdvantageKit/RealOutputs/Auto/Result`，变为 `SUCCESS` 即自动完成。
3. 结束按 `Ctrl+C` 停止。

详细操作见 [仿真验证场景](docs/reference/verification-scenarios.md) 与 [开发入门](docs/guidance/development.md)。

## 核心功能

- **底盘驾驶**：手柄遥控、锁轮、保向和自动对位。
- **自动路线**：Choreo 制作轨迹、PathPlanner 约束四轮运动，`straight`/`arc` 示例路线。
- **视觉定位**：融合轮组、陀螺仪与多相机 AprilTag 观测，供驾驶辅助和自动控制使用。
- **电梯**：遥控中按十字键上、下到达对应高度；使能后电梯先自动复位到底部，再响应请求；位置闭环由 TalonFX 完成，流程由唯一的上层状态机根图调度。
- **仿真与日志**：AdvantageScope 查看仿真运动，AdvantageKit 记录传感器输入并从日志重算定位/控制；CANdle 分区灯效随驾驶状态与联盟色变化。

## 代码导航

- [`Robot`](src/main/java/frc/robot/Robot.java) — 管理日志与周期顺序；[`RobotContainer`](src/main/java/frc/robot/RobotContainer.java) — 装配模块与连接依赖、协调周期入口与关闭。
- [`controls/`](src/main/java/frc/robot/controls/) — 手柄输入与按钮绑定。
- [`commands/drive/`](src/main/java/frc/robot/commands/drive/) — 驾驶与自动动作命令。
- [`subsystems/`](src/main/java/frc/robot/subsystems/) — 硬件机构（底盘、电梯）与模块（视觉、灯效）及各模式 IO 实现；位姿估计在底盘内。
- [`superstructure/`](src/main/java/frc/robot/superstructure/) — 唯一的上层状态机根图：状态和转移写在 `buildRootGraph()` 里，登记请求、编排机构动作。
- [`lib/`](src/main/java/frc/robot/lib/) — 各机构共用、和赛题无关的代码：复位类、仿真用的硬限位。
- [`opmode/auto/`](src/main/java/frc/robot/opmode/auto/) 与 [`pathplanning/`](src/main/java/frc/robot/pathplanning/) — 自动程序、轨迹装载缓存与跟随算法。

## 后续入口

- [AGENTS.md](AGENTS.md) — 改哪里、硬约束
- [架构](ARCHITECTURE.md) — 数据流与线程边界
- [开发入门](docs/guidance/development.md) — 怎么跑
