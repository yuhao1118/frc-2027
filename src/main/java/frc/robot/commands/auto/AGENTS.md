# 自动规则

轨迹按裸名由 `Choreo.loadTrajectory` 装载并缓存，运行期不校验字节、模型 SHA256 或样本约束——这些集中在生成期 `verify_assets.py`。装载失败返回空，对应 opmode 选中后 `AutoSequence` 自行转成 `FAULT` 停车，不让程序崩。

自动选择走 WPILib 2027 OpMode：`RobotContainer.registerOpModes` 把 Teleop、Hold、六条标定路线、轮径标定和八个 SysId 注册成 opmode，DS 直接选（原生下拉）。轨迹在 `RobotContainer` 构造时预载缓存。联盟与初始位姿策略在 `AutoSequence.initialize` 冻结；REAL 未知联盟拒绝自动。

`AutoSequence` 用 Choreo 原生跟随（`AutoFactory` + `drive::followTrajectory`），红方按 `AutoTrajectory.mirrorY` 镜像；连续段串接，末段后 `DriveToPose` 到位。取消或故障释放子命令并停车。回放走 AdvantageKit 原生 REPLAY。

TIMEOUT/CANCELLED/FAULT 不是成功。季节路线须经 Choreo GUI 生成及模型验收，当前脚本路线只用于保守标定。
