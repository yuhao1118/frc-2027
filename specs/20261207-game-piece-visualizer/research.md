# 调研记录

记录 AS 官方文档、官方 NoteVisualizer、三队源码与本项目现状的差异。每项包含来源、证据与采纳/不采纳理由。

## 1. AdvantageScope Game Piece Objects

来源：[AS 3D Field Tab 文档](https://docs.advantagescope.org/tab-reference/3d-field/) Game Piece Objects 节。本机 AS 26.0.0（从 app.asar 内 package.json 读取）。

证据：
- AS 支持 field-relative `Pose3d[]` 发布到日志输出键；Game Piece Objects 按用户手动配置选择 3D 模型显示。推荐 simple animations、sensor-triggered piece appearance。
- 组件（`Robot/Components`）是 robot-relative、由 base 位姿做父变换；Game Piece Objects 是 field-relative、不能挂载为 robot Component。
- `FRC:Axes` 的 `gamePieces=[]`（已核实，`BuiltIn3dFields` 配置）；`updateFieldDependentControls()` 只从当前 fieldConfig.gamePieces 生成模型选项。
- `GamePieceManager.setObjectData()` 只消费 object.poses，没有机器人父变换。
- 无"type 名自动匹配日志路径"的官方能力——用户手动选日志字段并指定模型。
- 官方 field 自带道具模型（autoAssets）：2023 Cone/Cube、2024 Note/High Note、2025 Coral/Algae、2026 Fuel。2025 Coral 资产自带位置校正 [-0.1508125,0,0]，属于 AS 模型本身定位；Java 不抄写。

采纳：Java 侧发布 field-relative `Pose3d[]` 到 `GamePieces/<key>`；用户在 AS 手动选字段并指定模型。robot→field 变换由 `GamePieceVisualizer` 用 `drive::getPose` 完成。同页多类型用 2025 field（Coral/Algae），同类多件用 2026 field（Fuel）；逐年切场地图核实历史外观。不制作跨赛季资产包，FieldAssembly 运行时布局不变。

不采纳：不将道具挂载为 robot Component（AS 不支持）；不依赖 AS 侧做 robot→field 变换；不硬编码模型路径；不写"手工添加模型"未核实兜底。

## 2. 官方 NoteVisualizer（AdvantageKit 2024 示例）

来源：[AdvantageKit kitbot_2024 NoteVisualizer](https://github.com/Mechanical-Advantage/AdvantageKit/blob/18a0219f60108e3dc1e8512d59fcba0e657770af/example_projects/kitbot_2024/src/main/java/frc/robot/util/NoteVisualizer.java)，commit `18a0219`。

证据：
- 静态类 + `private static Supplier<Pose2d> robotPoseSupplier`（mutable singleton），`setRobotPoseSupplier` 全局设置。
- `shoot()` 返回 `Command`，内部 `Commands.run` 每周期 `Logger.recordOutput("NoteVisualizer", new Pose3d[]{ startPose.interpolate(endPose, t/duration) })`，结束后发空数组。
- 位姿是 field-relative：`startPose = new Pose3d(robotPoseSupplier.get()).transformBy(launcherTransform)`。
- 弹道用 `interpolate` 线性插值。

采纳：`Logger.recordOutput` 发布 field-relative `Pose3d[]` 的模式；结束后发空数组清除显示。

不采纳：不采用全局可变 supplier 和独立 Command 计时动画，本项目选择实例注入+输入快照恢复；Command-based 弹道动画（v1 释放 = 消失）；弹道插值（不追求物理效果）。

## 3. 254-2025 SimulatedRobotState

来源：`/Users/yuhao1118/frc-workspace/research/repos/254-2025`，commit `ae1aa582b1cadb8462e6cb90718880d11a8f42b1`。文件：`src/main/java/com/team254/frc2025/simulation/SimulatedRobotState.java`。

证据：
- `updateSim()` 中 `computeCoralInRobotPose()` 返回单个 `Pose3d`，发布到 `Sim/HeldCoral/Pose3d`（单个 `Pose3d`，非 `Pose3d[]` 数组）；同理 `Sim/HeldAlgae/Pose3d`。
- 函数传入 `simDrive.getSimulatedDriveTrainPose()`，位姿是 **field-relative**（非 robot-relative 数组）。
- 道具位姿随 claw 位姿（pivot + extension）运动。
- 使用 MapleSim 做碰撞/拾取/计分模型。

采纳：道具位姿随机构位姿运动的原则。

不采纳：MapleSim 碰撞/拾取/计分模型；field-relative 发布方式（SimIO 产挂点局部快照，挂点供应者把它带到机器人坐标，visualizer 带到场地坐标）；不照搬代码，仅采纳随 claw 运动原则。

## 4. 1678-2026 ShotVisualizer 与 FieldSim

来源：`/Users/yuhao1118/frc-workspace/research/repos/1678-2026`，commit `0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677`。文件：`src/main/java/frc/lib/sim/field/rebuilt/ShotVisualizer.java`（[GitHub 固定 commit](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/sim/field/rebuilt/ShotVisualizer.java)）与 `src/main/java/frc/lib/sim/field/rebuilt/FieldSim.java`（[GitHub 固定 commit](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/sim/field/rebuilt/FieldSim.java)），同属 rebuilt 包。

证据：
- `ShotVisualizer.updateFuel()` 输出 `Translation3d[50]` 轨迹到 `Fuel Simulation/Trajectory`（轨迹线，非道具位姿）。
- 实际多球道具由 `FieldSim.java` 的 `logFuels()` 输出 `Translation3d[]` 到 `Fuel Simulation/Fuels`（非 `Pose3d[]`）。
- 有多球并发与重力抛物线积分。

采纳：显示分工——轨迹线与实际道具分离，v1 只做实际道具位姿。多件同类道具用数组承载。

不采纳：重力抛物线弹道；多球并发 manager 模式（v1 用完整快照，不引入 manager/事件总线）。

## 5. 2910-2025

来源：`/Users/yuhao1118/frc-workspace/research/repos/2910-2025`，commit `1b9e161c7719da0522ec826e2a48d2afb63232a5`。搜索范围：`src/main/java/` 下 Java 文件搜索 `GamePiece`、`Visualizer`、`CoralPose`、`AlgaePose`、`HeldCoral` 等关键词。

证据：未找到同类独立通用道具动画器。`RobotState.java` 及 `subsystems/Intake` 存在，但没有独立于机构的通用道具可视化层。

结论：确认"未找到可复用的独立通用道具动画器"这一事实。不猜测"可能隐藏"或"该队从不用仿真"。

## 6. 本项目现状

### main 基线 1e20ebe

- `RobotVisualizer`（`visualization/`）：纯输出层，5 项 robot-relative `Pose3d[]`，读 `elevator.positionMeters()`（已 processInputs），不读定位。`afterScheduler` 末端调用。静态几何常量（`ELEVATOR_MOUNT`、`ARM_OFFSET`、`SIDE_MECHANISM`）。
- `ElevatorIOSim`：官方 `ElevatorSim`，`processInputs` 记录 `positionMeters/velocityMps/appliedVolts/connected`。无道具概念。
- `Drive.getPose()` 返回 `localization.current().pose()`。
- `RobotContainer`：`beforeScheduler` 读输入 → 调度 → `afterScheduler` 渲染灯效 + `visualizer.update()`。

### 1778 分支（只读参考，未合入 main）

- `IntakeIOSim`：linebreak（`DIOSim` + `SimDevice` clear），pivot（`SingleJointedArmSim`），roller/centering（`DCMotorSim`）。linebreak 被遮挡 = 有道具。
- `RobotVisualizer`：8 组件（电梯 + arm + intake + 三滚筒），robot-relative。
- 分支路径：`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/1778-2025-superstructure`。

采纳：作为未来 IntakeIOSim adapter 的适配依据——linebreak 状态 → localPieces 判断有无道具；anchor 从 pivot/roller 几何算。

不采纳：不跨分支改动，不默认已合入。v1 不依赖 1778 分支代码。

## 7. 四年游戏道具与玩法参考

来源：各年官方 HTML 手册。

| 赛季 | 玩法 | 道具 | 核心区别 |
| --- | --- | --- | --- |
| [2023 CHARGED UP](https://firstfrc.blob.core.windows.net/frc2023/Manual/HTML/2023FRCGameManual.htm) | Grid 摆放 + Charge Station 平衡 | Cone（黄锥）、Cube（紫方） | 两类不同道具，摆放和朝向 |
| [2024 CRESCENDO](https://firstfrc.blob.core.windows.net/frc2024/Manual/HTML/2024GameManual.htm) | Speaker/Amp/Trap 投射 + Stage 攀爬 | Note（橙环）；High Note（带白胶带） | 环的转运/发射示意；High Note 仅 Note 外观变体 |
| [2025 REEFSCAPE](https://firstfrc.blob.core.windows.net/frc2025/Manual/HTML/2025GameManual.htm) | Reef/Processor/Net + Cage 攀爬 | Coral（白 PVC 管）、Algae（球） | 两类不同道具，Coral 随 claw |
| [2026 REBUILT](https://firstfrc.blob.core.windows.net/frc2026/Manual/HTML/2026GameManual.htm) | Hub 投射 + Tower 攀爬 | Fuel（黄泡沫球） | 多球，同类多件 |

结论：key 用字符串（非赛季枚举），支持同类多件（`Pose3d[]` 数组），支持多类型并存（多条日志路径）。四年核心区别：摆放和朝向、环的转运/发射示意、两类不同道具、多球。High Note 只作 Note 外观变体，不新增控制逻辑。不引入与机器人道具容量不同口径的场地总数。