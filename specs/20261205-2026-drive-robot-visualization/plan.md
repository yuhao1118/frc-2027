# 实施计划

Revision r2 / approved（桌面验收完成；真车未验）/ 用户确认：r2 已批准，原话（2026-12-05）「可以执行」。桌面 SIM/REPLAY/AS 已验，真车 FR-010 未验。

## 技术设计

### 线程/数据边界（不变）

周期顺序不变：`beforeScheduler` 读输入→定位→调度→`afterScheduler` 输出。可视化是纯输出层，在 `afterScheduler` 末端组装 `Pose3d[]`，只读本周期已 `processInputs` 的 Elevator 快照，不重复融合、不读估计器作真值、不进输入阶段、不消费 modulePositions/FusedPose。

### 改动1：swerve.json 重生成

改 `generation/ctre/swerve.json` 为旧真车 CombatA 值（见 spec §3.1 表），`python scripts/generate_swerve.py` 重生成 `TunerConstants6766.java`。生成文件不手改。CombatB `swerve-b.json` 与生成物不变。

CAN 总线用 `can_s1`（本工程现有 `CANPort.CAN_S1`，SystemCore 内置 CAN）。原生 port 已有官方枚举，生成物直接表达 `CANBus(CANPort.CAN_S1)`，不需要新 CAN 路径设计、不需要 IO 边界覆盖兜底。旧 `CANBus("CANivore")` 仅在 research 作历史来源，不在本轮方案保留。

### 改动2：标定增益官方 configs 生成 + 边界 apply

**输入**（`generation/ctre/` 增加）：

- `drive-slot0.json`：`schema_version="1"`、`model="TalonFX"`、`configs[].name="Slot0"`，params `kP=.15965973333333333`/`kS=.2568625`/`kV=.12205576154074074`/`kA=.008675472213333334`，`type="double"`，`param_value` 为 JSON **数字**。
- `steer-slot0.json`：kP100、kI0、kD.5、kS.1、kV2.501277226446281、kA0，同结构。

**生成脚本扩展**（`scripts/generate_swerve.py`）：在现有 swerve 生成后，对 drive/steer 两个 configs JSON 调用 `corvus configs java -i <input> -o <raw>`，保留 `generation/ctre/TalonConfigs6766.drive.java.raw`、`.steer.java.raw`。raw 是 `TalonFXConfiguration` 局部表达式（无 package/import/class），`integrate_ctre` 同款包装成 `generated/TalonConfigs6766.java`——factory 方法 `driveConfiguration()`/`steerConfiguration()` 每次返回**新 `TalonFXConfiguration`**（官方 configs raw 包装），不新增共享可变记录、不修改共享 Tuner 静态常量。原 raw 不手改。

**应用落点**（`DriveIOPhoenix.java`）：新增 `protected void configureSlot0(Slot0Configs driveSlot0, Slot0Configs steerSlot0)`（**拟实现接口，非现有方法**），对每个模块 `drivetrain.getModule(i).getDriveMotor().getConfigurator().apply(driveSlot0)`、`.getSteerMotor().getConfigurator().apply(steerSlot0)`。两个参数都是 `Slot0Configs`，**只 apply 这两个 Slot0**，检查返回 `StatusCode` 非 OK 即置 `resetFault` 并 `stop()`。**不允许任何整份 `TalonFXConfiguration` apply 候选**——严禁 apply 整份 default `TalonFXConfiguration` 覆盖 native feedback/inversion/currentlimits。

`DriveIOCombatA` 构造方法在 `super(...)` 之后调用 `configureSlot0(TalonConfigs6766.driveConfiguration().Slot0, TalonConfigs6766.steerConfiguration().Slot0)`；`DriveIOCombatB` 构造**不调用**该方法。所有 `setModuleTargets`/`characterize` 仍沿用已有 `resetFault` 门控，无新增 provider/分支识别/重试/数据契约。仅 COMBAT_A 真实 IO 路径；SIM/REPLAY 不碰。

**边界失败契约**：apply 返回非 OK → 标记 `resetFault=true`（复用现有 :258-263 的 `setModuleTargets` 故障分支 → `stop()`）。只写现有官方 `StatusCode`/configurator 契约，不自制重试框架/无意义 try-catch/循环；不手改 vendor。

### 改动3：DriveConfig 物理模型统一（A/B 各自配置）

当前 `DriveConfig.model(...)` 被 A/B 共享。改为 A/B 各自配置，CombatA 修改不影响 CombatB 原 54/6.0/Falcon：

`DriveConfig.combatA()`（替换共享 `model(...)` 调用）：
- `motor="KrakenX60"`、`massKg=46.2`、`inertiaKgMetersSquared=10.11099365`（标注旧 Choreo 导入、非实测）。
- `wheelRadiusMeters`/`driveRatio`/`steerRatio`/`couplingRatio`/`locations`/`slipCurrent` 仍从生成常量读（重生成后即旧真车值）。
- `maxModuleVelocity=5.12`（Java 控制数据，来源旧配置，非本轮实测；不再读 `frontLeft.SpeedAt12Volts`）。
- `maxVelocity=4.0`、`maxOmega=6`、`friction=1.2`、`maxSteerRate=12`、`canFd=true`、`proLicensed=false` 不变。
- `commissioned=true`。

`DriveConfig.combatB()`：保持原值（motor Falcon500/mass54/inertia6.0/maxModule=生成值/commissioned=false），不因 CombatA 改动而变。

同一 `DriveModel`（CombatA）被 PathPlanner `RobotConfig`/`ModuleConfig`（`Drive` 构造处）与 `PhysicsWorld`/`MotorModels` 共用；同步官方 Choreo 模型（mass46.2/inertia10.11099365/gearing6.026785714/radius1.960in/motor KrakenX60）重求解 `deploy/choreo/straight.traj`、`arc.traj`。96.7 仅作 corvus 输入原示例 `free_speed_rps`（未实测），派生的 `SpeedAt12Volts` 仅 open-loop 估算、native 闭环忽略；`DriveConfig.maxModuleVelocity` 独立取 5.12（来源旧配置），不从 96.7 反推极速；`PhysicsWorld` 与 Choreo 用已确认 KrakenX60 普通模型与统一 `DriveModel`，不混旧 PP settings。

### 改动4：RobotVisualizer

新增 `src/main/java/frc/robot/visualization/RobotVisualizer.java`（**不继承 Subsystem**）。下方为**拟实现示例，尚非生产实现或通过证据**——仅说明设计意图（`Logger` 为 `org.littletonrobotics.junction.Logger`）：

```java
// 纯计算/输出：从已记录的 Elevator 输入快照算 5 项 robot-relative 组件位姿并发布。
// 不消费 modulePositions/FusedPose/Localization；机身移动由 AS base 位姿带动。
package frc.robot.visualization;

import frc.robot.subsystems.elevator.Elevator;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/** afterScheduler 末端调用；REPLAY 同路径从恢复输入重算。 */
public class RobotVisualizer {
  private static final Translation3d MOUNT = new Translation3d(-0.18, 0, 0.10);
  private final Elevator elevator;

  public RobotVisualizer(Elevator elevator) {
    this.elevator = elevator;
  }

  public void update() {
    double h = elevator.positionMeters();
    Pose3d[] components = new Pose3d[5];
    Rotation3d identity = new Rotation3d();
    components[0] = new Pose3d(MOUNT, identity);
    components[1] = new Pose3d(MOUNT.plus(new Translation3d(0, 0, h / 2)), identity);
    components[2] = new Pose3d(MOUNT.plus(new Translation3d(0, 0, h)), identity);
    components[3] = new Pose3d(
        MOUNT.plus(new Translation3d(0.0889, 0, 0.22225 + h)), identity);
    // 侧面机构绝对位姿，不随 h
    components[4] = new Pose3d(new Translation3d(-0.3302, 0, 0.17145), identity);
    Logger.recordOutput("Robot/Components", components);
  }
}
```

- `RobotContainer.afterScheduler`（:281-286）末端调用 `visualizer.update()`。
- 只读 `elevator.positionMeters()`（`inputs.positionMeters`，本周期已 `processInputs`）。不从 NT 读计算值、不把日志字段当直接 Java 属性。
- base 位姿不进数组、不输出重复字段；base 由 AS 绑 `Localization/FusedPose`。
- REPLAY 同路径。

![1778 GLB 几何预览](assets/1778-geometry-preview.png)

图：真实 GLB 几何研究预览（原字节读取应用 Rz90*Rx90），非 AdvantageScope/SIM 验收。佐证 component 级联规则与安装基准 mount=(-.18,0,.10)。

### 改动5：AdvantageScope 资产

`dashboards/advantagescope/assets/Robot_1778_2025/` 放 6 GLB 原字节 + config.json（name=1778-2025-demo，整体 `Rz90*Rx90`，component `zeroedRotations(x90,z90)`、`zeroedPosition` 全 0）。仅供桌面 AS，不塞 `src/main/deploy`。现有 `dashboards/advantagescope/README.md` 同步选择 assets 父文件夹 + base 绑 FusedPose + `Robot/Components` 绑 component 步骤。

### 风险与顺序

1. 增益 apply 须在 `TunerSwerveDrivetrain` 构造后、首次 `setControl` 前完成；apply 失败复用 `resetFault`→`stop()`，不自制重试。
2. CombatA/B 各自配置：现有共享 `model(...)` 是相同工厂硬编码值（非可变共享对象、无副作用），改 `combatA()` 自带配置即可使 CombatA 独立于 CombatB。
3. 可视化依赖电梯已存在（已验收），无新机构风险。
4. 实施顺序：swerve.json 重生成 → configs 生成脚本扩展 + factory → DriveConfig A/B 拆分 → DriveIOPhoenix apply → Visualizer → AS 资产 + README → SIM 验收 → REPLAY 验收 → 文档。

## 改动对应

| 需求 | 涉及文件或行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001 | `generation/ctre/swerve.json`、`generated/TunerConstants6766.java` | 改输入重生成 | build + 比对 |
| FR-002 | `generation/ctre/{drive,steer}-slot0.json`、`scripts/generate_swerve.py`、`generated/TalonConfigs6766.java`、`DriveIOPhoenix.java` | configs 生成 + apply 仅 Slot0 + 边界故障 | 换算测试 + 代码审查 |
| FR-003 | `README.md`（CombatA 迁移状态/标准生成两入口/AS 入口）、`ARCHITECTURE.md`（生成来源两入口/可视化纯输出层）、`src/main/java/frc/robot/subsystems/drive/AGENTS.md`（生成链两种输入 + apply 仅 Slot0）、`docs/guidance/calibration.md`（生成增益与硬件前提）、`docs/reference/coordinates-config.md`（robot-relative 组件坐标）、`docs/reference/logging.md`（`Robot/Components` 新输出契约）、`dashboards/advantagescope/README.md`（assets 父目录 + base/component 绑定） | 澄清生成链两种输入与可视化输出契约 | 文档审查 |
| FR-004 | `DriveConfig.java`、`Drive.java`(PP config)、`PhysicsWorld`、`deploy/choreo/*` | A/B 各自配置 + 统一模型 + 重求解 | 代码 + Choreo 审查 |
| FR-005 | 完整 Robot SIM | 驾驶 + 电梯 + 禁用 | wpilog 曲线 |
| FR-006 | `RobotVisualizer.java`、`RobotContainer.afterScheduler`、AS 资产 | 5 元素纯 robot-relative Pose3d[] + 截图 | wpilog + AS 截图 |
| FR-007 | REPLAY | 同路径重算逐帧对比 | REPLAY 对比 |
| FR-008 | 验收诚实 | 真实截图 + base yaw 90 校验 + 未跑不填通过 | 报告 |
| FR-009 | 边界不回归 | CombatB/mock 不动、现有测试 | 代码审查 + 测试 |
| FR-010 | 真车设备验收 | 固件/端口/ID/offset/小范围运动；本轮无授权 | 报告标注缺口 |

## 主流程步骤表

一张紧凑表覆盖配置阶段（启动一次）与每周期阶段（10ms）的运行时数据流。新方法标「拟实现接口」，现有接口标「现有」。

| 阶段 | 角色 | 输入 | 动作 | 输出 | 失败/恢复分支 |
| --- | --- | --- | --- | --- | --- |
| 配置·启动 | `DriveIOCombatA`（真实 IO） | `TunerConstants6766` + `TalonConfigs6766` factory | `super(...)` 建 `TunerSwerveDrivetrain`（现有），再调用 `configureSlot0(driveConfiguration().Slot0, steerConfiguration().Slot0)`（拟实现接口）仅 apply 两个 `Slot0Configs` | 模块 drive/steer 增益已配置 | `StatusCode` 非 OK → `resetFault=true` → `stop()`，不重试、不默认 gain 继续 |
| 配置·启动 | `DriveConfig.combatA()`（配置工厂） | 重生成 `TunerConstants6766` 几何/传动 + 旧 Choreo mass/inertia | 返回 KrakenX60/46.2/10.111/5.12/`commissioned=true` 的 `DriveModel` | PP `RobotConfig`/`ModuleConfig` 与 `PhysicsWorld` 共用同一 DriveModel | 无运行时分支；模型不一致则在验收暴露 |
| 配置·启动 | `DriveIOCombatB`（真实 IO） | `TunerConstants12429` | `super(...)`，**不调用** `configureSlot0` | B 不受 A 增益影响 | 无 |
| 每周期·输入 | `RobotContainer.beforeScheduler`（现有） | 手柄/底盘/视觉/灯效设备 + Elevator `processInputs` | 读一次并记录，`drive.updateLocalization()` 融合位姿 | 本周期输入快照（含 `Elevator/Position`） | 输入只读一次；后台线程只复制缓存并入队 |
| 每周期·可视化 | `RobotVisualizer.update()`（拟实现接口） | `elevator.positionMeters()`（本周期快照） | 算 5 项纯 robot-relative `Pose3d[]` | `Logger.recordOutput("Robot/Components", ...)` | 不读 modulePositions/FusedPose；不进输入阶段 |
| 每周期·AS 渲染 | 桌面 AdvantageScope 26.0.0（验收侧，非代码） | wpilog 的 `Robot/Components` + `Localization/FusedPose` | base 绑 FusedPose 带动整套 components | 3D 机身随机动 + 电梯随高度伸缩（低/高位截图验收） | 截图为批准实施后验收，几何预览图不作 AS 验收 |
| REPLAY·重算 | REPLAY 进程（`AKIT_LOG_PATH`） | `Logger.processInputs` 恢复的 `Elevator/Inputs` | 同一 `RobotVisualizer.update()` 代码路径重算 | `Robot/Components` 逐帧对比一致 | 输入由 Logger 恢复，无设备；真值不作控制 |
