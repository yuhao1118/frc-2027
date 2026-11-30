# 实施依据

批准前的完整调研保存在 [starter research](../../docs/plans/2027-starter-research.md)。实施阶段继续核对实际依赖源码/API，所有下列结论已落实到当前代码。

| 来源 | 确认结论 | 实施位置 |
| --- | --- | --- |
| CTRE corvus 26.70.0 / Phoenix26.70 alpha2 源码 | 生成底盘、ModuleRequest、RawHeading、独立信号时间戳 | generated、PhoenixConfiguration、DriveIOPhoenix |
| PathPlanner 2027 alpha4.1 源码 | generator 已离散化；ModuleConfig 带载极速影响 torqueLoss | DriveModel.maxModuleVelocity 与 Drive generator |
| Choreo 2027 alpha3 源码/格式 | v3 SwerveSample、split、事件与 AutoFactory 生命周期 | AutoSequence、TrajectoryRepository、资产生成 |
| AdvantageKit alpha7 / WPILib alpha8 | ns 时间戳；WPILOGReader 跳过 ReplayOutputs 且丢末周期 | 显式终止周期、receiver 捕获、Startup 完整 forEach |
| PhotonVision 固定 Dev 源码/JNI | MultiTag、曝光历史航向、延迟交付仿真 | PhotonFrameSolver、VisionIOPhotonVisionSim |
| Team254 AdvantageScope 4.1 实际保存文件及官方 main Field3dController | 保存布局结构、FRC:Axes、cone Pose2d 来源 | dashboards/advantagescope |
| Houston / Team254 / Team1678 一手仓库 | 历史/预测、轨迹+停点、朝向驾驶组织 | 只复用职责与基础行为，不复制未定义赛季目标 |

保守路线由本工程脚本生成，不声称 Choreo 求解器优化。轮径、耦合、相机外参与 4.7 m/s 带载极速均是待测参数；本轮没有把仿真结果写成真实机器人标定。
