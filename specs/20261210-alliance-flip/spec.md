# 红蓝换边 Lite Spec

日期：2026-12-10；Revision：r1；状态：complete。
用户确认：r1 已确认（2026-12-10，「可以，我觉得默认场地都是旋转对称的就行了」；「你写完文档直接开干吧」）；实施后用户自行验证并确认逻辑正确（2026-12-10，「停下来吧，我验证过了，逻辑是对的」）；关联 spec：无。

> **方案结论**：红方轨迹和红方目标位姿都用 Choreo 的联盟变换得到（`Trajectory.flipped()` 与 `ChoreoAllianceFlipUtil.flip`），即蓝方版本绕场心旋转 180°。删除误用的 `Trajectory.mirrorY()` 和手写的 `mirror()`。

## 1. 需求与边界

**问题。** DS 联盟为红时，[FieldTransforms.java](../../src/main/java/frc/robot/field/FieldTransforms.java) 第 20–25 行对轨迹调用 `Trajectory.mirrorY()`。Choreo 对它的定义是同一联盟半场内的左右镜像：x 不变，y 取反，朝向和角速度取反，不换边。`straight` 在红方下的起点是 (2, 6.07)，与蓝方起点 (2, 2) 同在蓝方半场。

实车上这会让位姿估计和轨迹矛盾：自动开始时估计器被重置到这个蓝方起点，而车停在红方；相机给出的位姿在红方，与估计相差约 12.5 m。估计器不按距离拒收视觉，跟随误差饱和，直到超时。仿真里看不出来，因为 `DriveIOSim.resetPose` 会把模型搬到轨迹起点。

同一个文件第 27–33 行的 `mirror()` 是另一套公式（x 变为场长减 x，y 不变），只用于对位练习点，与轨迹的变换不一致。

**目标。**

1. 红方轨迹和红方目标位姿都是蓝方版本换边到红方的结果，用同一个变换。
2. 选中路线时的预览与实际运行显示同一条轨迹。

**默认假设。** 场地按旋转对称处理，换边即绕场心旋转 180°：x 变为场长减 x，y 变为场宽减 y，朝向加 180°。依据是 WPILib 2027.0.0-alpha-8 自带的 2026 Rebuilt 官方布局：32 个 AprilTag 绕场心旋转 180° 后全部成对，按场长镜像只有 20 个成对。

**不做的事。**

- 不改跟随算法、自动开始时重置位姿的做法和日志键。
- 不增加按赛季切换对称性的配置。

## 2. 现状与方案

### 2.1 调研

四家的红蓝换边都是绕场心旋转 180°。`mirrorY` 只在 AdvantageKit6766 中出现，用途是同一联盟内换左右起点的变体。

| 项目 | 做法 | 采纳结论 |
| --- | --- | --- |
| Choreo（本项目用 2027.0.0-alpha-3） | [ChoreoAllianceFlipUtil.java](https://github.com/SleipnirGroup/Choreo/blob/e25a6c84b66acb5a463dcadd1eee2b4f82fcd968/choreolib/src/main/java/choreo/util/ChoreoAllianceFlipUtil.java#L432) 第 432 行的默认联盟变换是 `rotatedAround`，即绕场心旋转 180°；`Trajectory.flipped()` 与 `ChoreoAllianceFlipUtil.flip(pose)` 都用它。第 127–146 行的 `MirroredY` 是同一联盟半场的左右镜像 | 采纳：轨迹和位姿都交给 Choreo 的联盟变换，不手写公式 |
| AdvantageKit6766（`dbbac62`） | [AutoModeSelector.java](../../../AdvantageKit6766/src/main/java/frc/robot/AutoModeSelector.java) 第 50–64 行把 `AllianceFlipUtil.shouldFlip()` 传给 Choreo 的 `AutoFactory`，由它自动换边；目标点用 `AllianceFlipUtil.apply`（旋转 180°）。`mirrorY` 挂在可调开关 `shouldMirror` 下，之后仍叠加换边 | 采纳“轨迹与目标点用同一个换边定义”。不保留手动左右镜像开关，本项目暂无此需求 |
| 254（2025，`ae1aa58`） | [FlippingUtil.java](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/lib/pathplanner/util/FlippingUtil.java#L12-L66) 用一个按赛季设置的对称性开关（当年为旋转），统一翻转位置、朝向、速度与前馈 | 对称性只定义一处。本项目直接用 Choreo 的默认值，不另写开关 |
| 1678（2026，`0f403dd`） | [FieldLayout.java](https://github.com/frc1678/C2026-Public/blob/0f403dd8f3ad1f7d0dbe0c1bd23b24c210f41677/src/main/java/frc/lib/util/FieldLayout.java#L335-L364) 的 `handleAllianceFlip` 旋转 180°；轨迹把红方标志传给 Choreo 的 `flipped()` / `sampleAt` | 与本项目做法一致 |
| 2910（2026，`921c85b`） | [AutoChooser.java](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/921c85bf725fbd9c488eb7d557e0e065640da095/src/main/java/org/frc2910/robot/autos/AutoChooser.java#L81-L99) 为每个联盟各建一个 `AutoFactory`，起点位姿与命令按联盟缓存 | 不采纳：本项目已由容器统一提供联盟，不需要两套工厂 |

### 2.2 方案

**FieldTransforms。** 两个同名重载表达同一件事：红方目标是蓝方目标换边后的结果。

```java
// 在固定蓝方场地坐标中按联盟换边：红方目标取蓝方目标的换边副本。
// 命令冻结目标时只转换一次，定位坐标不会随联盟改变。
public final class FieldTransforms {
  private FieldTransforms() {}

  public static Pose2d alignmentPose(boolean red) {
    return forAlliance(FieldConstants.ALIGN_PRACTICE_POSE, red);
  }

  /** 红方轨迹与红方位姿都用 Choreo 的联盟变换，两者始终一致。 */
  public static Trajectory<SwerveSample> forAlliance(Trajectory<SwerveSample> blue, boolean red) {
    if (red) {
      return blue.flipped();
    }
    return blue;
  }

  public static Pose2d forAlliance(Pose2d blue, boolean red) {
    if (red) {
      return ChoreoAllianceFlipUtil.flip(blue);
    }
    return blue;
  }
}
```

- `mirror(Pose2d, boolean, double)` 删除，调用方和测试改用 `forAlliance`。
- `alignmentPose` 不再需要 `Field`：换边由 Choreo 按它的场地常量完成（2026 为 16.541 m × 8.0692 m；项目加载的官方布局为 16.541 m × 8.069 m，宽度相差 0.2 mm）。`ControlBindings.install` 与 `alignmentCommand` 随之去掉 `field` 参数，`FieldTest` 核对两组尺寸在 1 mm 内一致。

**预览。** `AutoFactory.preview` 按当前联盟记录轨迹，与 `FollowTrajectory` 用同一个变换；联盟未知或为蓝时记录蓝方原轨迹。

**改动位置。**

| 文件 | 改动 |
| --- | --- |
| `field/FieldTransforms.java` | 按上面的代码替换 |
| `controls/ControlBindings.java`、`RobotContainer.java` | `alignmentPose` 调用去掉 `field` 参数 |
| `opmode/auto/AutoFactory.java` | 预览按联盟换边 |
| `FieldTest.java`、`FollowTrajectoryTest.java`、`DriveAssistTest.java` | 断言从“左右镜像”改为“绕场心旋转 180°” |
| `pathplanning/AGENTS.md`、`FieldConstants.java` 注释、根 `AGENTS.md`、`verification-scenarios.md`、`frc-run/SKILL.md` | 把“镜像路线”“`mirrorY`”的描述改为换边 |

**效果。** `straight` 在蓝方从 (2, 2) 驶向 (4, 2)，在红方从 (14.54, 6.07) 驶向 (12.54, 6.07)。

**影响范围。** 改动限于 `field/` 的联盟变换、一处调用和自动预览，不改跟随算法、日志键、模式与设备边界，按 Lite 处理。

| ID | 要改变的行为 | 可判定的验收标准 |
| --- | --- | --- |
| FR-001 | 红方轨迹换到红方半场 | 红方每个采样点满足：x 与蓝方之和等于 Choreo 场地常量的场长，y 之和等于场宽，朝向相差 180°，角速度与蓝方相同 |
| FR-002 | 目标位姿与轨迹用同一个换边 | `alignmentPose(true)` 与蓝方练习点满足同一组位置和朝向关系；对换边结果再换边一次回到原位姿 |
| FR-003 | 预览与运行显示同一条轨迹 | DS 选红方并选中 `straight`、尚未使能时，`Auto/Trajectory` 的第一个点约为 (14.54, 6.07)；使能后记录的是同一条轨迹 |
| FR-004 | 蓝方行为不变 | 蓝方下 `straight` 的 `Auto/Trajectory` 仍从 (2, 2) 到 (4, 2)，`Auto/Result` 为 `SUCCESS` |
| FR-005 | 文档与规则同步 | 活动文档和 `src/main/java` 中不再出现 `mirrorY` 和“按场长镜像” |

## 3. 实施与验证

按 [任务清单](tasks.md) 实施，按 [测试计划](test-plan.md) 验证。

验证在本机 macOS 进行；实车、Windows 和 Linux 不在本次范围。

## 4. 修订记录

| Revision | 改变了什么 | 更新了哪些文档 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版 | spec、tasks、test-plan | 已确认（2026-12-10） |

## 5. 最终结果

已提交并本地合入 `main`，未推送；任务 worktree 与分支已清理。基线 `0a4b982`。

**最终行为**

- 红方轨迹和红方目标位姿都由 Choreo 的联盟变换得到（`Trajectory.flipped()` 与 `ChoreoAllianceFlipUtil.flip`），即绕场心旋转 180°；`Trajectory.mirrorY()` 和手写的 `mirror()` 不再使用。
- `alignmentPose` 只接收联盟参数，`ControlBindings.install` 不再接收 `Field`。
- 选中路线时的预览按当前联盟换边，与运行时记录的是同一条轨迹。
- `pathplanning/AGENTS.md`、根 `AGENTS.md`、`verification-scenarios.md`、`frc-run/SKILL.md` 与 `FieldConstants.java` 注释已同步。

**验证（macOS）**

| 项目 | 结果 |
| --- | --- |
| 代码检查 | FR-005 的三条 grep 均无输出 |
| 普通测试 | `./gradlew spotlessApply build` 通过，103 项测试，失败、错误和跳过均为 0 |
| 仿真 | 红方 `straight`、红方 `arc`、蓝方 `straight` 均为 `SUCCESS`，红方轨迹在红方半场；数值见 [测试计划](test-plan.md) |
| 回放对照 | 三份日志各回放一次，`Auto/` 下各字段与源日志一致 |

仿真由项目外的临时入口启动真实 `Robot`，用官方 `DriverStationSim` 注入联盟、OpMode 和使能；日志保存在 `.trae/evidence/alliance-flip/`。

**实施中的修正**

Choreo 的场地宽度常量是 8.0692 m，项目加载的官方布局是 8.069 m，相差 0.2 mm。测试改为按 Choreo 的常量核对换边关系，并增加一项用例确认两组尺寸在 1 mm 内一致。目标、范围和验收标准不变。

**未验证**

- 实车、Windows 和 Linux。
- AdvantageScope 截图：桌面自动化未完成，按用户要求停止。
