# 自动规则

轨迹按裸名由 `Choreo.loadTrajectory` 装载并缓存（`pathplanning.TrajectoryRepository`），运行期不校验字节、模型 SHA256 或样本约束——这些集中在生成期 `verify_assets.py`。装载失败返回空，对应 opmode 选中后 `FollowTrajectory` 自行转成 `FAULT` 停车，不让程序崩。

自动选择走 WPILib 2027 原生注解 OpMode：`@Autonomous` 标注的 `HoldAuto` 与六条标定路线（`opmode/auto/`）由 `LoggedOpModeRobot` 自动扫描 `frc.robot` 子包注册，DS 直接选（原生下拉），不再用 `CommandOpMode` 包装或 `registerOpModes`。轨迹在 `RobotContainer` 构造时预载缓存。联盟与初始位姿策略在 `FollowTrajectory.initialize` 冻结；REAL 未知联盟拒绝自动。路线 OpMode 选中（disabled）即经 `disabledPeriodic` 预览 `/RealOutputs/Auto/Trajectory` 与 `Auto/Name`，使能后由 `FollowTrajectory` 记录实际跟随。

`FollowTrajectory`（`commands/drive/`）对单条 Choreo 轨迹做过点门控跟随（`pathplanning.GatedTrajectoryFollower`）：普通路段按时间跟随轨迹速度前馈加位置 PID，遇到 `pass`/`settle` 事件标记必须按实际位姿与速度验收才推进参考进度；未通过时参考进度停在门时间，命令始终是同一「前馈 + PID」公式，参考随 `phase` 连续，不出现两阶段跳变。末端无显式 `settle` 时自动补一个。红方按 `Trajectory.mirrorY` 镜像。取消或故障停车。调参与门容差在 `pathplanning.TrajectoryConstants`。

分段不在跟随器或 `FollowTrajectory` 内拼接；一条轨迹一次跟随，需要分段就显式拆成两个命令。`continuous` 路线当前整条跟随。

TIMEOUT/CANCELLED/FAULT 不是成功。季节路线须经 Choreo GUI 生成及模型验收，当前脚本路线只用于保守标定；为路线加 `pass`/`settle` 标记属后续工作。
