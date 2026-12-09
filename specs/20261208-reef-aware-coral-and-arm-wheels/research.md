# 调研记录

## 1778 参考实现（2025 Reefscape 赛季）

仓库：`/tmp/frc-1778-2025-reference`；commit：`217cfdb6589dd6054423131d7f218d7c9b74bc71`。

### Arm.kt L109–126：sideCloserToReef

```kotlin
val directionTowardReefCenter: Rotation2d =
    (BLUE_REEF_CENTER.mirrorIfRed() - Swerve.estimatedPose.translation).angle
val directionTowardRight = Swerve.estimatedPose.rotation.rotateBy(Rotation2d.kCW_90deg)
fun angleBetween(r1: Rotation2d, r2: Rotation2d) = Math.acos(r1.cos*r2.cos + r1.sin*r2.sin)
val ang = angleBetween(directionTowardReefCenter, directionTowardRight)
return if (PI/2 - deadzoneAngle < ang && ang < PI/2 + deadzoneAngle) Side.Neither
    else if (ang < Math.PI/2) Side.Right
    else Side.Left
```

- deadzoneAngle = 20°。reef 中心方向与 robot-right 方向夹角 ≈90° 时 Neither（车头正对/背对 reef）；<90° Right（reef 偏右）；>90° Left。
- 红联盟只镜像 reef 中心 X，定位一直蓝坐标。

采纳：直接移植此算法到 `ReefStrategy.compute`。

### Arm.kt L175–228：positionFromAngle

两等价候选：`wrapTo0_2PI(angle)`（正分支）和 `wrapTo0_2PI(angle) - 2π`（负分支），过滤到 ±350° 行程。

分支选择：
- Neither → 最近
- Right + arm<π/2 → 负分支（向左绕，背离 reef）
- Right + arm≥π/2 → 正分支
- Left + arm>-π/2 → 正分支（向右绕，背离 reef）
- Left + arm≤-π/2 → 负分支

reef 近距离钳制：
- arm>π/2 && target<π/2 && reefRight && !safeReef → `max(target, π - SAFE_INSIDE_ROBOT_ANGLE)`
- arm<-π/2 && target>-π/2 && reefLeft && !safeReef → `min(target, -π + SAFE_INSIDE_ROBOT_ANGLE)`
- SAFE_INSIDE_ROBOT_ANGLE = 40°

采纳：直接移植分支选择和钳制逻辑。

### Superstructure.kt L294–306：scoringTransitions

```kotlin
Transition(place, after) { Elevator.atSetpoint && Arm.atSetpoint &&
    if(place == State.PlaceL2 || place == State.PlaceL3) Arm.atSafePlacementDistance() else true}
```

- L2/L3 Place→After 要求安全放置距离（60in=1.524m）；L4/L1 无此门。
- `atSafePlacementDistance` = pose 到 reef 中心距离 > 1.524m。

采纳：CoralStageMachine.handlePlaceScore 加 L2/L3 门。

### Constants.kt L74, L264–265

```kotlin
val BLUE_REEF_CENTER = Translation2d(Units.inchesToMeters(176.75), Units.inchesToMeters(158.5))
val SAFE_DISTANCE_FROM_REEF_CENTER = Units.inchesToMeters(70.0)  // 1.778 m
val SAFE_PLACEMENT_DISTANCE = Units.inchesToMeters(60.0)         // 1.524 m
```

176.75in = 4.48945m, 158.5in = 4.0259m。reef 中心 X 是 driver-station 面（tag 18, x=144in）与 barge 面（tag 21, x=209.5in）的中点：(144+209.5)/2 = 176.75in。Y = field_width/2 = 158.5in。

采纳：硬编码常量到 ReefStrategy。

## 2910 参考实现

仓库：`/Users/yuhao1118/frc-workspace/research/repos/2910-2025`；`RobotState.java` L117–174。

2910 用 `RobotState` 估计器管理位姿，reef 面通过 AprilTag ID 映射，不硬编码 reef 中心。结构参考，不照搬——1778 的硬编码常量更简单且够用。

不采纳：2910 的 reef 面选择策略（依赖完整 AprilTag 映射和 SCORING_LOCATIONS 表，超出本任务范围）。

## 254 参考实现

仓库：`/Users/yuhao1118/frc-workspace/research/repos/254-2025`；`ReefscapeUtil`/`ClawFactory`。

254 的 reef 面定位和 claw 机构与 6766 不同。结构参考，不照搬。

不采纳：254 的机构设计。

## 差异与取舍

| 方面 | 1778 | 6766 当前 | 本任务 |
| --- | --- | --- | --- |
| arm side 选择 | 自动（sideCloserToReef） | 手动（Back 按钮） | L2-L4 自动 + 手动一次覆盖 |
| 等价角分支 | reef 感知二选一 | 最近等价 | L2-L4 reef 感知，其他最近 |
| reef 钳制 | positionFromAngle 内每周期 | 无 | MotionConstrainer 每周期 |
| Place→After 门 | L2/L3 安全放置距离 | 无 | L2/L3 安全放置距离 |
| reef 中心 | 硬编码 | — | 硬编码（同 1778） |
| 定位质量门槛 | 直接读 estimatedPose | healthy/precise | precise（保守） |

## 缺口

- `Fields.FRC_2025_REEFSCAPE_WELDED` 枚举已从 WPILib alpha8 `org/wpilib/fields/Fields.java` 确认存在，原生场长 17.548m/场宽 8.052m。
- 2025 Reefscape welded 与 2026 Rebuilt welded 是两个不同比赛的场地，不是同一布局的微差。本任务直接使用 2025 官方布局，不承诺与旧 2026 源日志几何兼容。reef 中心常量以 1778 源码常量为准。
