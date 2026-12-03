# 自动规则

自动由 `pathplanning/`（轨迹装载与跟随算法）和 `opmode/auto/`（DS 可选的自动模式）配合实现。

## 轨迹装载

- `TrajectoryRepository` 按裸名用 `Choreo.loadTrajectory` 装载并缓存，在 `RobotContainer` 构造时预热。
- 运行期不校验字节、模型 SHA256 或样本约束——这些集中在生成期 `tools/verify_assets.py`。
- 装载失败返回空；对应 opmode 选中后 `FollowTrajectory` 自行转成 `FAULT` 停车，不让程序崩。

## 自动模式选择

走 WPILib 2027 原生注解 OpMode：`@Autonomous` 标注的 `HoldAuto` 与六条标定路线由 `LoggedOpModeRobot` 自动扫描 `frc.robot` 子包注册，DS 原生下拉直接选。不再用 `CommandOpMode` 包装或 `registerOpModes`。

- 路线 OpMode 选中（disabled）时经 `disabledPeriodic` 预览 `Auto/Trajectory` 与 `Auto/Name`，供 AdvantageScope 提前查看。
- 联盟与初始位姿策略在 `FollowTrajectory.initialize` 冻结；REAL 未知联盟拒绝自动。
- 联盟轨迹变换由 `FieldTransforms.forAlliance` 处理，当前保留红方 `Trajectory.mirrorY` 约定；场地转换不在命令或跟随器内实现。

## 跟随算法

`FollowTrajectory`（`commands/drive/`）对单条 Choreo 轨迹做过点门控跟随，核心算法在 `GatedTrajectoryFollower`（纯算法，可回放）：

- **普通路段**按时间跟随：命令 = 轨迹速度前馈 + 位置 PID，始终同一个公式。
- **遇到 `pass` / `settle` 事件**：必须按实际位姿与速度验收才推进参考进度 `phase`；未通过时 `phase` 卡在门时间。参考位姿与速度随 `phase` 连续，不出现两阶段跳变。
- 末端无显式 `settle` 时自动补一个，保证终点必须验收到位。
- 调参与门容差在 `TrajectoryConstants`。

> pass 门只验位置（过点不停）；settle 门验位置、朝向、速度、角速度并持续一段时间（停车到位）。当前标定路线没有中途门，只有末端自动补的 settle；为赛季路线加 pass/settle 中途门是后续工作。

## 边界

- 分段不在跟随器内拼接：一条轨迹一次跟随，需要分段就显式拆成两个命令。`continuous` 路线当前整条跟随。
- 取消或故障时停车。`TIMEOUT` / `CANCELLED` / `FAULT` 都不是成功，进度满格也不等于成功。
- 赛季路线须经 Choreo GUI 生成及模型验收；当前 `tools/generate_trajectories.py` 生成的路线只用于保守标定，未过 Choreo 求解器优化。

算法实现见 `GatedTrajectoryFollower`；与 Choreo 原生跟随的差异见根 AGENTS 的开发导航。
