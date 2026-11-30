# 自动规则

轨迹按裸名由 `Choreo.loadTrajectory` 装载并缓存，运行期不校验字节、模型 SHA256 或样本约束——这些集中在生成期 `verify_assets.py`。装载失败返回空并记日志，选择命中失败转成 `FAULT` 停车命令，不让程序崩。

`AutoSelector` 上电预载所有注册轨迹；`autonomousInit` 只取缓存，不做文件 IO。选择器用 `SendableChooser` 下拉，活动项 + 轨迹项显式注册。联盟与初始位姿策略在 initialize 冻结；REAL 未知联盟拒绝自动。

`AutoSequence` 用 Choreo 原生跟随（`AutoFactory` + `drive::followTrajectory`），红方按 `AutoTrajectory.mirrorY` 镜像；连续段串接，末段后 `DriveToPose` 到位。取消或故障释放子命令并停车。回放走 AdvantageKit 原生 REPLAY，不再有显式可回放时钟。

TIMEOUT/CANCELLED/FAULT 不是成功。季节路线须经 Choreo GUI 生成及模型验收，当前脚本路线只用于保守标定。
