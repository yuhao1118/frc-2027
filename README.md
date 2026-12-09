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
- **电梯**：遥控中按十字键上、下到达对应高度；位置闭环由 TalonFX 完成，流程由唯一的上层状态机根图调度。
- **仿真与日志**：AdvantageScope 查看仿真运动，AdvantageKit 记录传感器输入并从日志重算定位/控制；CANdle 分区灯效随驾驶状态与联盟色变化。


单 Xbox 同时操作驾驶与机构。三机构（电梯 + 左摆动手臂 + 翻转 intake）各为唯一资源 Subsystem，Superstructure 纯协调。机构键位优先级每周期按 B/X/Back 上升沿 → RT/A/Y 按住 → RB → LT → 空闲取首个匹配；Dpad 只改选择，LT 才执行准备。Coral L2–L4 得分时 arm 侧根据 reef 近侧自动选择并锁定（抬起时背离 reef 绕行）；Idle 中按 Back 手动切侧作为下一次动作的一次覆盖。详见 [spec](specs/20261208-reef-aware-coral-and-arm-wheels/spec.md)。

SIM 默认自动物料：取料、转运、L1 和 Algae 得分连续送料约 0.5 秒后触发物料事件。Coral L2–L4 的出料事件缩短到约 0.15 秒，清空仍由电流与无料观测确认。

如需手动测试卡料/空载/超时，在 SIM GUI 把 `sim:material/automatic` 设为 false 恢复手动 `sim:arm:rollerBlocked/blocked` 与 `sim:intake:linebreak/clear`。

### SIM 键盘

从本工作区启动上面的 SIM GUI 命令，在 `Joysticks` 确认 `Keyboard 0` 分配到 `Joystick[0]`，在 `Robot State` 选择 `Teleoperated`，`OpMode` 选择 `Teleop` 并使能；初次练习建议 DS 面板的联盟选 `Blue 1`。点击 GUI 的空白处使窗口获得焦点，使用英文输入法；不要停留在编辑键位的输入框里。刚使能或禁用后若机构停在 `FAULT_LATCHED`，先松开所有动作键，再按一次 Esc 恢复。

左手负责驾驶，右手 J/K/L 分别取料、准备、得分。驾驶轴按住后渐进增大，松开回中；机器人停车仍受真实控制和物理约束。Space 是按住锁轮，Esc 是机构取消，不是全车急停；需要停止整车输出时在 GUI 选择 `Disabled`。

| 键盘 | 手柄输入 | 操作 |
| --- | --- | --- |
| W / S | 左摇杆 Y | 场地前进 / 后退 |
| A / D | 左摇杆 X | 场地左移 / 右移 |
| Q / E | 右摇杆 X | 左转 / 右转 |
| 左 Shift（按住） | LB | 25% 慢速驾驶 |
| Space（按住） | L3 | X 锁轮 |
| F（点按） | Start | 以当前车头重置驾驶前方参考 |
| J（按住） | RT | 地面取 Coral / Algae |
| U（按住） | A | Coral 臂源站取料 / Algae 清障 |
| I（按住） | Y | Coral 源站 intake 取料 / Algae reef 取料 |
| K（按住） | LT | 准备得分，必要时自动转运 |
| L（按住） | RB | 得分；与 K 一起按住直到出料结束 |
| O（点按） | X | 切 Coral / Algae 模式 |
| P（点按） | Back | 切手臂 Left / Right 侧 |
| Esc（点按） | B | 取消机构动作并安全收起；故障恢复需先松键 |
| 顶排 1 / 2 / 3 / 4（点按） | Dpad Right / Down / Left / Up | Coral 选 L1 / L2 / L3 / L4；Algae 分别选 Barge / Low / Processor / High |

**Coral L4 示例**：默认 Coral 模式，按住 J 至转运完成、`HeldPiece=CORAL_ARM`，然后松开 J；点按 4，按住 K，待机构到位后继续按住 K 并按住 L，直到 `HeldPiece=NONE` 且回到 Idle，再松开 K/L。其他 Coral 档位把 4 换成 1、2 或 3，L1 会自动反转转运后从 intake 出料。

**Algae Processor 示例**：空载 Idle 时点按 O 切到 Algae；点按 2 选低位（4 为高位），按住 I 从 reef 取料或按住 J 从地面取料，直到 `HeldPiece=ALGAE_ARM`、进入 Rest 后松键；点按 3 选 Processor，按住 K 等到位，再同时按住 K/L 完成出料。Barge 改为点按 1。动作完成后先松开原动作键，才能接受下一次请求。

需要确认动作进度时，打开 GUI 的 NetworkTables 面板，查看 `AdvantageKit/RealOutputs/Superstructure/SystemState` 和 `HeldPiece`。`HeldPiece=CORAL_ARM` / `ALGAE_ARM` 表示物料已确认在手臂，`NONE` 表示放料后已清空；准备得分还要等机构到位。

自动由 DS 的 opmode 选择器选择：`Hold`、两条简单测试路径 `straight / arc`，以及轮径标定和行走/转向正反向动态、准静态电压辨识。联盟在自动 opmode 开始时冻结；赛季路线在 2027 开题后自行制作。

如需手动测试卡料/空载/超时，在 SIM GUI 把 `sim:material/automatic` 设为 false 恢复手动 `sim:arm:rollerBlocked/blocked` 与 `sim:intake:linebreak/clear`。

### SIM 键盘

从本工作区启动上面的 SIM GUI 命令，在 `Joysticks` 确认 `Keyboard 0` 分配到 `Joystick[0]`，在 `Robot State` 选择 `Teleoperated`，`OpMode` 选择 `Teleop` 并使能；初次练习建议 DS 面板的联盟选 `Blue 1`。点击 GUI 的空白处使窗口获得焦点，使用英文输入法；不要停留在编辑键位的输入框里。刚使能或禁用后若机构停在 `FAULT_LATCHED`，先松开所有动作键，再按一次 Esc 恢复。

左手负责驾驶，右手 J/K/L 分别取料、准备、得分。驾驶轴按住后渐进增大，松开回中；机器人停车仍受真实控制和物理约束。Space 是按住锁轮，Esc 是机构取消，不是全车急停；需要停止整车输出时在 GUI 选择 `Disabled`。

| 键盘 | 手柄输入 | 操作 |
| --- | --- | --- |
| W / S | 左摇杆 Y | 场地前进 / 后退 |
| A / D | 左摇杆 X | 场地左移 / 右移 |
| Q / E | 右摇杆 X | 左转 / 右转 |
| 左 Shift（按住） | LB | 25% 慢速驾驶 |
| Space（按住） | L3 | X 锁轮 |
| F（点按） | Start | 以当前车头重置驾驶前方参考 |
| J（按住） | RT | 地面取 Coral / Algae |
| U（按住） | A | Coral 臂源站取料 / Algae 清障 |
| I（按住） | Y | Coral 源站 intake 取料 / Algae reef 取料 |
| K（按住） | LT | 准备得分，必要时自动转运 |
| L（按住） | RB | 得分；与 K 一起按住直到出料结束 |
| O（点按） | X | 切 Coral / Algae 模式 |
| P（点按） | Back | 切手臂 Left / Right 侧 |
| Esc（点按） | B | 取消机构动作并安全收起；故障恢复需先松键 |
| 顶排 1 / 2 / 3 / 4（点按） | Dpad Right / Down / Left / Up | Coral 选 L1 / L2 / L3 / L4；Algae 分别选 Barge / Low / Processor / High |

**Coral L4 示例**：默认 Coral 模式，按住 J 至转运完成、`HeldPiece=CORAL_ARM`，然后松开 J；点按 4，按住 K，待机构到位后继续按住 K 并按住 L，直到 `HeldPiece=NONE` 且回到 Idle，再松开 K/L。其他 Coral 档位把 4 换成 1、2 或 3，L1 会自动反转转运后从 intake 出料。

**Algae Processor 示例**：空载 Idle 时点按 O 切到 Algae；点按 2 选低位（4 为高位），按住 I 从 reef 取料或按住 J 从地面取料，直到 `HeldPiece=ALGAE_ARM`、进入 Rest 后松键；点按 3 选 Processor，按住 K 等到位，再同时按住 K/L 完成出料。Barge 改为点按 1。动作完成后先松开原动作键，才能接受下一次请求。

需要确认动作进度时，打开 GUI 的 NetworkTables 面板，查看 `AdvantageKit/RealOutputs/Superstructure/SystemState` 和 `HeldPiece`。`HeldPiece=CORAL_ARM` / `ALGAE_ARM` 表示物料已确认在手臂，`NONE` 表示放料后已清空；准备得分还要等机构到位。

## 代码导航

- [`Robot`](src/main/java/frc/robot/Robot.java) — 管理日志与周期顺序；[`RobotContainer`](src/main/java/frc/robot/RobotContainer.java) — 装配模块与连接依赖、协调周期入口与关闭。
- [`controls/`](src/main/java/frc/robot/controls/) — 手柄输入与按钮绑定。
- [`commands/drive/`](src/main/java/frc/robot/commands/drive/) — 驾驶与自动动作命令。
- [`subsystems/`](src/main/java/frc/robot/subsystems/) — 硬件机构（底盘、电梯）与模块（视觉、灯效）及各模式 IO 实现；位姿估计在底盘内。
- [`superstructure/`](src/main/java/frc/robot/superstructure/) — 唯一的上层状态机根图：缓冲请求、编排机构动作。
- [`opmode/auto/`](src/main/java/frc/robot/opmode/auto/) 与 [`pathplanning/`](src/main/java/frc/robot/pathplanning/) — 自动程序、轨迹装载缓存与跟随算法。

## 后续入口

- [AGENTS.md](AGENTS.md) — 改哪里、硬约束
- [架构](ARCHITECTURE.md) — 数据流与线程边界
- [开发入门](docs/guidance/development.md) — 怎么跑
