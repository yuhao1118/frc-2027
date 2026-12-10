# Drive 位姿估计器 Full Spec

日期：2026-12-10；Revision：r1；状态：approved。
用户确认：r1 已确认（2026-12-10，四项待确认的答复记在第 5 节，「开始实现」）。
关联 spec：替代 [Localization 装配归属](../20261210-localization-ownership/spec.md) 确定的分工，那份 spec 已完成，不追改。与分支 `fix/auto-trajectory-jerk`（自动起步修复）有 10 个文件重叠，两个分支改完一起合入 `main`。

> **方案结论**：`Drive` 持有位姿估计器，是位姿的唯一来源。`Vision` 把合格帧交给 `drive.addVisionObservation(...)`。`localization/` 目录删除，融合代码移到 `subsystems/drive/DrivePoseEstimator.java`，由 `Drive` 创建。融合算法不变，日志键由 `Localization/*` 改为 `Drive/*`。

## 1. 背景与目标

上一份 spec 让容器创建 `Localization`，再注入 `Drive` 和 `Vision`。位姿的提供方因此是 `Localization`，不是底盘。254、1678 和本项目 2026 赛季代码都把估计器放在底盘。

目标：

1. `Drive` 提供唯一位姿。位姿、速度、重置、健康状态和视觉融合入口都在 `Drive` 上。
2. `Vision` 调用 `Drive` 的接口融合视觉观测。
3. 删除 `localization/` 模块。

不做的事：

- 不改融合算法。时间对齐、健康判定、首次多标签播种、历史缓冲和预测保持原样。
- 不改 IO。`DriveIO` 仍只交原始轮组批次，估计在主线程计算，Phoenix 内部位姿仍只作诊断。
- 不改 `resetPose` 与仿真模型的关系。

## 2. 现状

[RobotContainer.java](../../src/main/java/frc/robot/RobotContainer.java) 第 62–67、79 行创建定位器并注入底盘、视觉和灯效：

```java
this.localization = new Localization(driveConfig, now(), RobotState::isDisabled);
var driveBuilt = DriveAssembly.create(mode, driveConfig, localization);
this.vision =
    VisionAssembly.create(mode, visionConfig, field, driveBuilt.io(), localization, now());
lights.installPersistent(this::alliance, localization::healthy, localization::precise);
```

[Drive.java](../../src/main/java/frc/robot/subsystems/drive/Drive.java) 第 78–82 行把九个输入字段包成 `DrivetrainObservation` 交给定位器。[Vision.java](../../src/main/java/frc/robot/subsystems/vision/Vision.java) 第 65 行同样把观测交给定位器：

```java
// Drive.readInputs()
localization.addDrivetrainObservation(drivetrainObservation());

// Vision.updateInputs()
localization.addVisionObservation(new VisionObservation(...));
```

命令另外经 `drive.localization()` 取健康状态，例如 [DriveToPose.java](../../src/main/java/frc/robot/commands/drive/DriveToPose.java) 第 118 行的 `drive.localization().precise()`。

强队的拆分和采纳结论见 [调研](research.md)。

## 3. 拟议方案

改后的装配与调用：

```java
// RobotContainer：先建底盘，再把它交给视觉和灯效
var driveBuilt = DriveAssembly.create(mode, driveConfig, now());
this.drive = driveBuilt.drive();
this.vision =
    VisionAssembly.create(mode, visionConfig, field, driveBuilt.io(), drive, now());
lights.installPersistent(this::alliance, drive::poseHealthy, drive::posePrecise);

// Drive.readInputs()：记录输入后更新自己的估计器
public void readInputs() {
  io.updateInputs(inputs);
  Logger.processInputs("Drive/State", inputs);
  // 先更新里程计，本周期随后的视觉融合才能取到历史位姿。
  poseEstimator.update(inputs);
}

// Vision.updateInputs()
drive.addVisionObservation(new VisionObservation(...));
```

`Drive` 的对外接口：

| 用途 | 现在 | 改后 |
| --- | --- | --- |
| 当前位姿、朝向、速度 | `drive.getPose()`、`getRotation()`、`getVelocity()` | 不变 |
| 重置位姿 | `drive.resetPose(pose)` | 不变 |
| 位姿是否可用、是否精确 | `drive.localization().healthy()`、`.precise()` | `drive.poseHealthy()`、`drive.posePrecise()` |
| 曝光时刻的历史航向 | `localization::sampleHeading`，`VisionAssembly` 使用 | `drive::sampleHeading` |
| 融合视觉观测 | `localization.addVisionObservation`，`Vision` 使用 | `drive.addVisionObservation` |
| 取估计器对象 | `drive.localization()` | 删除 |

各部分的职责：

- `Drive`：位姿的唯一来源，同时负责轮组控制。
- `DrivePoseEstimator`（`subsystems/drive/`，包内私有）：原 `Localization` 的全部算法，由 `Drive` 创建，不对外暴露。
- `Vision`：筛选帧，合格帧调用 `drive.addVisionObservation`。
- `RobotContainer`：装配，不再创建定位器。

每周期的顺序不变：`drive.readInputs()` 更新里程计，`vision.updateInputs()` 融合视觉，然后是 `lights.readInputs()` 和 `drive.stopIfUnhealthy()`。

### 变化范围

| 方面 | 是否变化 | 说明 |
| --- | --- | --- |
| `Drive`（Mechanism） | 变 | 新增估计器字段；构造函数第四个参数由 `Localization` 改为时钟 |
| Config | 不变 | |
| Assembly | 变 | `DriveAssembly.create(mode, config, clock)`；`VisionAssembly.create` 改为接收 `Drive` |
| IO | 不变 | 输入字段和记录方式不变 |
| 定位模块 | 删除 | `localization/` 目录和它的 `AGENTS.md` |
| SIM / REPLAY | 不变 | 估计仍在主线程由记录的输入重算 |
| 日志契约 | 变 | `Localization/*` 改为 `Drive/*`，字段名和含义不变 |
| 依赖 | 不变 | |

### 删除范围

| 删除项 | 原用途 | 处理 |
| --- | --- | --- |
| `localization/Localization.java` | 融合算法 | 移到 `DrivePoseEstimator.java` |
| `localization/AGENTS.md` | 定位规则 | 并入 `subsystems/drive/AGENTS.md` |
| `subsystems/drive/DrivetrainObservation.java` | 把底盘输入的九个字段包一层交给定位器 | `Drive` 直接用自己的输入更新估计器，不再需要 |
| `Drive.localization()` | 取估计器对象 | 调用方改用上表中的 `Drive` 接口 |
| `DriveIO.addVisionMeasurement`（`DriveIO.java` 第 81–82 行）和 `FakeDriveIO` 中的同名实现 | IO 层的视觉观测入口，默认空实现 | 没有调用方，删除 |
| `VisionObservation` 的六参构造 | 来源名缺省为 `legacy` 的构造 | 只被上面的 `FakeDriveIO` 实现使用，删除 |
| 估计器的四参构造 | 可以传入融合噪声的构造 | 没有调用方，删除；只保留使用 `FusionParameters.defaults()` 的构造 |

## 4. 需求与验收

| ID | 需求 | 可判定的验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | `Drive` 持有估计器并提供全部位姿接口 | `src/main/java` 中没有 `Localization` 类和 `localization` 目录；`new DrivePoseEstimator(` 只出现在 `Drive.java`；`Drive` 没有返回估计器对象的方法 | test-plan 第 1 节 |
| FR-002 | `Vision` 把合格观测交给 `Drive` | `Vision.updateInputs()` 调用 `drive.addVisionObservation`；`Vision`、`VisionAssembly` 不再接收 `Localization` | test-plan 第 1、2 节 |
| FR-003 | 容器只做装配 | `RobotContainer` 不创建定位器，先建 `Drive`，再把它交给 `Vision` 和灯效 | test-plan 第 1、2 节 |
| FR-004 | 融合结果不变 | 用改动前录的仿真日志回放，原 `Localization/` 下 9 个字段与源日志逐样本一致 | test-plan 第 3 节 |
| FR-005 | 顺序和停车行为不变 | 每周期先更新里程计、后融合视觉；禁用或位姿不可用时停车；仿真中 `Drive/FusedPose` 与 `Simulation/GroundTruth` 重合 | test-plan 第 2、4 节 |
| FR-006 | 日志键改为 `Drive/*` | 代码、布局文件和活动文档中不再出现 `Localization/`；AdvantageScope 布局能显示机器人 | test-plan 第 1、4 节 |
| FR-007 | 文档与规则同步 | 活动 AGENTS、`ARCHITECTURE.md`、`README.md` 和 docs 按 `Drive` 持有位姿描述 | test-plan 第 1 节 |

## 5. 实施与未决问题

按 [实施计划](plan.md)、[任务清单](tasks.md) 和 [测试计划](test-plan.md) 实施。

### 已确认的决定

| # | 问题 | 决定 |
| --- | --- | --- |
| 1 | 融合代码放在哪里 | 包内私有的 `DrivePoseEstimator`。 |
| 2 | 日志键是否改名 | 改为 `Drive/*`。 |
| 3 | 与 `fix/auto-trajectory-jerk` 的先后 | 在当前分支上实施，不等待那个分支合入。两个分支改完一起合入 `main`，重叠的 10 个文件在合并时处理冲突。 |
| 4 | 没有调用方的代码 | 删除三项：`DriveIO.addVisionMeasurement` 和 `FakeDriveIO` 中的同名实现、`VisionObservation` 的六参构造、估计器的四参构造。`predict()`、`samplePose()` 移到估计器后保留。 |

### 验证缺口

- 本机没有实车日志，融合结果不变只能用仿真日志验证。
- 实车、Windows 和 Linux 不在本次范围。

## 6. 修订与交付

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版 | spec、plan、research、tasks、test-plan | 已确认（2026-12-10） |

实施完成，最终行为、验证结果和未验证项见 [验收报告](report.md)。
