# 视觉与视觉里程计简化 — 实施记录

> 历史实施记录。原始成绩保留，旧生成与检查入口以 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 为准，不作为当前验收结果。

研究/交接依据：仓库根 `handoff.md`（上一轮调研产出，本次据此实施）。

## 范围

按 `handoff.md` 第 4 节接手重点 1–4 实施简化；第 5 节的实车验收不在本次范围（无实车）。

## 实施内容

### 1. 收敛筛选（FrameObservation / Localization）

删除无强队依据的门槛：

| 删除项 | 原位置 | 依据 |
| --- | --- | --- |
| 距离硬上限 `TooFar`（6 m） | `FrameObservation.rejection` | 6328/1678 默认路径无距离硬上限，远距离靠标准差降权 |
| 单标签距离上限（4 m） | `WeakSingleTag` | 同上 |
| 历史残差 `TranslationOutlier` | `Localization.outlierRejection` | 强队默认路径无固定位置跳变门槛 |
| 航向差 `HeadingOutlier` | 同上 | 强队默认路径无航向差门槛 |
| 快转 `FastRotation`（6 rad/s） | `Localization.observe` | 强队默认路径无角速度门槛 |
| 解算倾斜 roll/pitch ≤20° | `NonPlanarPose` | 1678 用真实 IMU 俯仰，不据此加相机解算倾斜筛选 |
| 歧义范围 `InvalidAmbiguity` | `FrameObservation.rejection` | 与单标签歧义判定重复 |

保留有依据的门槛：单标签歧义 ≤0.2（PhotonVision 建议）、场地边界外扩 0.5 m（6328）、解算高度（6328 经验值 −0.5～+1.0 m）、NoTags、NonFinite、时间顺序。

### 2. 收敛时间和状态

- 删除额外照片年龄（`MAX_CAPTURE_AGE_SECONDS=.4`）与同步年龄（`MAX_TIME_SYNC_AGE_SECONDS=5`）门槛；过期帧交给定位历史范围（1.5 s 缓冲）自然丢弃。
- `canInitialize` 去掉速度/角速度门限与冗余 `hasHeading`，只留 `!seeded && disabled && suitableForInitialization()`。
- `suitableForInitialization` 简化为 `independentHeading && tagCount >= 2`（去掉 distance<3 与 ambiguity<0.2；多标签歧义本就≈0）。
- 保留：逐相机时间单调（`OutOfOrder`）、reset 后旧帧（`BeforeReset`）、历史范围（`NoOdometryHistory`）。

### 3. 一条融合流程 + 起始权重

- `FusionParameters` 删除 `visionScale` 字段（始终为 1，且为倍率另建调参入口正违反交接要求）。
- 起始权重落地（`handoff.md` 第 3 节）：
  - 视觉 XY 基础标准差 0.05 m，下限 0.03 m；航向 0.15 rad，下限 0.05 rad；公式保持 距离²/Tag数。
  - 里程计 XY / yaw 过程参数 0.02 m / 0.01 rad。
- IMU 辅助航向不重复加权（`yawStdDev=1e6`）保持。

### 4. 修正实际入口

- `RobotContainer.loadField` 去掉 REPLAY 跳过：回放也读场地文件。
- `VisionAssembly.create` 回放分支用场地做筛选（IO 仍为空，帧由 Logger 恢复），不再一律判 NotConfigured。
- `docs/guidance/tuning.md` 删除已失效的 `-PvisionScale` 行，更新里程计参数与视觉标准差行。

## 改动文件

- `src/main/java/frc/robot/subsystems/vision/FrameObservation.java`
- `src/main/java/frc/robot/subsystems/vision/Vision.java`
- `src/main/java/frc/robot/subsystems/vision/VisionAssembly.java`
- `src/main/java/frc/robot/RobotContainer.java`
- `src/main/java/frc/robot/localization/Localization.java`
- `src/test/java/frc/robot/subsystems/vision/FrameObservationTest.java`
- `src/test/java/frc/robot/subsystems/vision/VisionTest.java`
- `src/main/java/frc/robot/localization/AGENTS.md`
- `docs/guidance/tuning.md`

## 验证

`./gradlew test` 全绿；`checkstyleMain`/`checkstyleTest` 通过；`tools/check_documentation.py` 通过。

重点测试：`LocalizationTest`、`VisionTest`、`FrameObservationTest`、`PhotonPhysicsSimTest` 均通过。测试随筛选简化同步更新：去掉对 sync-age/stale-age/离群拒绝的断言，改为覆盖时间顺序、解算高度、场地边界、单标签歧义；`VisionTest` 原“离群”用例改为场地外帧（仍被 `OutsideField` 拒绝）。

## 未验证项

- 实车精度验收（静止测量、六条地毯路径、停点 ≤5 cm/2°）未做：本次无实车，且相机外参仍为示例、commissioned=false、场地图为练习场，需先实测标定。
- 相机端（PhotonVision UI）是否另有筛选未查，不在机器人端路径结论内。
