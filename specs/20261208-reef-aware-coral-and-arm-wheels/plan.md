# 实施计划

## 技术设计

### 数据流

```
Localization.current().pose()  ─┐
controls::allianceKnown        ─┤
controls::redAlliance          ─┼→ Superstructure 每周期 computeReefContext()
drive.localization().precise() ─┤   → ReefContext(side, safeReef, safePlacement, valid, allianceKnown)
field.getFieldLength()         ─┘
```

Superstructure 在 `resolveStageTargetIfNeeded`（阶段进入时）用 ReefContext 锁定 reefSide；
在 `writeEffectiveAndControl`（每周期）用 live ReefContext 传给 MotionConstrainer 做净空钳制。

### ReefStrategy 纯策略（新文件）

职责：

1. `compute(pose, reefCenter, allianceKnown, precise)` → `ReefContext`
   - pose==null || !precise || !allianceKnown → `invalid()`（NEITHER, false, false）
   - 否则算 reef 近侧（1778 算法）+ 距离净空
2. `resolveReefAwareArmTarget(raw, armMeasured, reefSide)` → double
   - 两等价候选（正/负分支），wrap 后至少一个在 ±350° 行程内，无需兜底
   - 按 reefSide 选：RIGHT+arm<90°→负；LEFT+arm>-90°→正；NEITHER→最近
   - 用 if/else 不用三目嵌套
3. `clampReefProximity(armTarget, armMeasured, reef, reefClampActive)` → double
   - reefClampActive=false → 不钳制（L1/Algae/普通取料不受影响）
   - reefClampActive=true 且不可信 → 返回 armMeasured（hold，不放行）
   - reefClampActive=true 且可信 → 1778 钳制规则

常量源 FieldConstants.BLUE_REEF_CENTER（不再硬编码在 ReefStrategy）。

### StageTargetResolver 改动

`resolveContinuousArmTarget` 新增 `ReefSide` 参数：
- `reefSide != NEITHER` → `ReefStrategy.resolveReefAwareArmTarget`
- `reefSide == NEITHER` → 原 `nearestEquivalentOnBranch`（保持 L1/Algae/Idle 行为）

`resolveStageTarget` 透传 `ReefSide`。

### MotionConstrainer 改动

`constrainMotion` 新增 `ReefContext` + `boolean reefClampActive` 参数。顺序改为：
1. 先对 stage arm 目标做 reef 限制（`clampReefProximity`）
2. 再车内约束做最终解算（`constrainArmAngle`）

否则车内 clamp 可能把危险 target 0 变成 90°..140°，使 reef 条件 target<90 不再成立而放行。

### Superstructure 改动

构造器新增参数：
```java
Supplier<Pose2d> poseSupplier,
BooleanSupplier allianceKnownSupplier,
BooleanSupplier preciseSupplier,
Supplier<Translation2d> reefCenterSupplier
```
（reef 中心由 FieldGeometry.reefCenter 供应，已按联盟镜像；不再需要 redAllianceSupplier/fieldLength）

新字段：
- `lockedReefSide` — 动作链锁定的 reef 侧
- `reefSideLocked` — 是否已锁定
- `reefClampActive` — reef 净空钳制激活（Coral L2–L4 得分链及安全回收）
- `startupIdle` — 启动待机（首次使能无机构动作时 arm UP）

`resolveStageTargetIfNeeded`：
- 判断 `reefAware = isCoralL2L3L4Scoring(state)`
- 首次进入 reef-aware：
  - 若侧不可判定（定位失效/NEITHER）且无手动覆盖 → hold（不解析新目标，等定位恢复）；hold 期间三机构保持固定快照、roller OFF、ready=false
  - 侧可判定 → 手动覆盖消费一次（`consumeManualSideOverride`），否则自动选 side；锁定 reefSide；`reefClampActive = true`
- 后续 reef-aware：用 lockedReefSide
- 非 reef-aware：重置锁定，用 NEITHER
- reef-aware 但未锁定时，定位恢复则 `forceResolve = true` 重新触发

`writeEffectiveAndControl`：每周期 computeReefContext，传 liveReef + reefClampActive 给 MotionConstrainer。

`resolveCurrentTargets`：startupIdle 且 CORAL_IDLE → (DOWN, UP, IDLE, UP, OFF)。

`transitionTo`：首次进入非 operational 状态（非 Idle/Cancel/SideChange/Fault）时 `startupIdle = false`。禁用/使能不清 startup（disable/enable 不触发 transitionTo 到 scoring 状态）。

`update`：物料清空确认后 `material.resetFeed()`（防 PLACE 等待净空误超时）。`MaterialSimulation` 新增 `CORAL_PLACE_SCORE` 与 `CORAL_AFTER_SCORE` 共用实际 OUT/SLOW_OUT 连续 0.5 秒自动清料；L3/L4 PLACE OFF 不会触发；`automatic=false` 不自动解除真实卡料。

reefClampActive 释放：回到 Idle 且 arm 已到 DOWN 区（|angleModulus|<π/2）或已远离 reef（atSafeReefDistance）时关闭。

`checkTimeouts`：按实际限制暂停对应机构运动计时。定位/联盟/无侧等待时三机构固定快照、roller OFF、ready false，三轴计时一并暂停；reef 钳制确实改变 arm 目标时暂停 arm 计时；arm 受限经车内约束抬高电梯 effective、使电梯无法达到 stage 目标时电梯也暂停；intake 不受 reef 限制继续计时。限制解除后继续累计可运动时间，真正超时仍 fault。非"距离近一律免超时"，也非"电梯/intake 永不暂停"。

`enterFault`：不清除 reefClampActive/reefSideLocked（禁用/故障恢复保留安全回收上下文）。

`recordOutputs`：新增 ReefContext 日志（side, safeReef, safePlacement, valid, allianceKnown, lockedReefSide, manualOverride, reefClampActive, startupIdle, waitingReason）。

### SelectionState 改动

新增 `manualSideOverride` boolean。
- `commitSide`（SIDE_CHANGE UP 阶段调用）→ `manualSideOverride = true`
- `consumeManualSideOverride()` → 返回当前值并置 false（reef-aware 得分动作启动时消费一次）
- `markActionCompleted` → 不清除（side-change 完成和非得分取料不消费覆盖）
- `resetToIdle` → `manualSideOverride = false`

### StageContext 改动

新增 `boolean atSafePlacementDistance()` — 供 CoralStageMachine 的 Place→After 门查询。

### CoralStageMachine 改动

`handlePlaceScore`：
```java
if (ctx.ready()) {
    if ((level == L2 || level == L3) && !ctx.atSafePlacementDistance()) {
        return; // 合法等待
    }
    ctx.enter(CORAL_AFTER_SCORE, RB);
}
```

### RobotVisualizer 改动

- `ARM_ROLLER_OFFSET` 改 `(0.0597035382, 0, 0.5334)`
- 新增 `ARM_ROLLER_FAR_OFFSET = (0.2451235382, 0, 0.5334)`
- `computeComponents` 返回 `Pose3d[9]`
- 组件 5 旋转改 `new Rotation3d(0, armRollerRad, 0)`（arm-local Y）
- 组件 8：位置 = armPos + FAR_OFFSET.rotateBy(armRot)，旋转 = `new Rotation3d(0, -armRollerRad, 0).rotateBy(armRot)`
- 6/7 intake 原样

### FieldConstants 改动

```java
public static final Fields LAYOUT = Fields.FRC_2025_REEFSCAPE_WELDED;
public static final Translation2d BLUE_REEF_CENTER = new Translation2d(4.48945, 4.0259);
```

### FieldGeometry 改动

```java
public static Translation2d reefCenter(Field field, boolean red) { ... }
```
红方按共享 Field 场长镜像 X。组合根把此查询供应者接到 Superstructure。

### RobotContainer 改动

构造器注入：
```java
this.superstructure = new Superstructure(
    elevator, arm, intake, now(),
    () -> drive.localization().current().pose(),
    controls::allianceKnown,
    () -> drive.localization().precise(),
    () -> FieldGeometry.reefCenter(field, controls.redAlliance()));
```

### 风险

- `Fields.FRC_2025_REEFSCAPE_WELDED` 枚举已从 WPILib alpha8 确认（原生场长 17.548m/场宽 8.052m）。
- reef 中心常量源 1778 Constants.kt，归 FieldConstants；红方镜像由 FieldGeometry 基于共享 Field 场长计算。
- SIM 有已知初始位姿，precise 在 SIM 中成立（非 false）。

## 改动对应

| 需求 | 涉及文件或行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001 | FieldConstants.java | 改 LAYOUT 枚举 | T1 |
| FR-002 | ReefStrategy.java(新), StageTargetResolver.java | 新增 ReefStrategy + resolveContinuousArmTarget 加 ReefSide | T2 |
| FR-003 | Superstructure.java | lockedReefSide 字段 + resolveStageTargetIfNeeded 逻辑 | T3 |
| FR-004 | ReefStrategy.java, MotionConstrainer.java | clampReefProximity + constrainMotion 加 ReefContext | T4 |
| FR-005 | CoralStageMachine.java, StageContext.java | Place→After 门 + atSafePlacementDistance | T5 |
| FR-006 | ReefStrategy.java, Superstructure.java | invalid() 上下文 + 日志 waitingReason | T6 |
| FR-007 | MotionConstrainer.java | reef 钳制在所有非 Idle 状态生效（含 CANCEL） | T7 |
| FR-008 | SelectionState.java, Superstructure.java | manualSideOverride 标志 | T8 |
| FR-009 | RobotVisualizer.java | 8→9 组件，偏移/旋转改 | T9 |
| FR-010 | 全部纯策略类 | 不访问 CAN/NT，只接受传入依赖 | T10 |
| FR-011 | README, ARCHITECTURE, AS README, coordinates-config | 文字同步 | 阅读 |
