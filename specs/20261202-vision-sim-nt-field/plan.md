# 实施顺序

> 历史方案。旧生成器和自建检查入口已由 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 替代，本文保留当时实施顺序。

将 NT 传输与质量选择分别验证，再接入标准场地图。多标签优先，可靠完整单标签优先于历史航向辅助；每一步都以独立真值和当前锁定版本为依据。

1. 阅读根及视觉/定位 AGENTS、README、ARCHITECTURE、坐标与日志约定，检查当前分支和未提交改动。在任务分支实施，保留用户已有改动。
2. 明确每台相机的 NT 名称、逻辑名称和句柄所有权。拆分模拟生产端与真实 VisionIOPhotonVision 读取端；通过 Assembly 组合，而不提升实车 commissioning 状态。
3. 保留 PhysicsWorld 曝光历史、30 FPS、延迟队列和种子。到期通过 PhotonCameraSim.submitProcessedFrame 发布；将离群故障移至传感器生成位置。读取侧不增加模拟测量入口。
4. 跑 NT 身份、时间和单次消费测试，核对 heartbeat、时间同步元数据和框架队列深度。测试步进与 NT 本地交付使用受控同步，不给主循环加入等待。
5. 实例化 VisionSystemSim 的标准场地图，注册同一布局和相机；保留自有调度，禁用第二套自动生成。增加当前真值、相机、可见目标与 estimatedRobot 叠加。
6. 确认 Telemetry 的实际后端和 Field2d 发布路径；用兼容仪表盘实测，保存截图。不能只凭 Telemetry.log 调用存在就判为可见。
7. 在共用 Solver 实现多标签 → 可靠完整单标签 → 历史航向辅助 → 无解的顺序。质量判断和解算选择同一目标，保留无效 ambiguity，区分“完整姿态弱”和“整帧无效”。
8. 仅配置 ambiguity 阈值，默认 0.2；距离只保留现有融合降权，area 只记录诊断。验证近/远低歧义标签均优先使用完整 PnP，不增加距离切换条件或额外规则开关。
9. 可靠完整单标签设置独立视觉航向；成功辅助解不被 WeakSingleTag 误拒绝，仍仅融合平移。保留多标签自动初始化与旧日志语义。
10. 完成 test-plan.md，运行适合本次修改的普通测试和 build，核对 REPLAY 不建生产端；同步日志与架构说明。
11. 更新 tasks.md 和 report.md，交付可评审 diff 与未验证项。提交、推送和真实设备操作由用户另行授权。

主要文件：

- [VisionIOPhotonVisionSim.java](../../src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVisionSim.java)：生产、队列和故障位置。
- [VisionIOPhotonVision.java](../../src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVision.java)、[VisionIOGroup.java](../../src/main/java/frc/robot/subsystems/vision/VisionIOGroup.java)：真实读取与多相机身份。
- [VisionAssembly.java](../../src/main/java/frc/robot/subsystems/vision/VisionAssembly.java)：模式装配与资源关闭。
- [FrameObservation.java](../../src/main/java/frc/robot/subsystems/vision/FrameObservation.java)、[Vision.java](../../src/main/java/frc/robot/subsystems/vision/Vision.java)、[Localization.java](../../src/main/java/frc/robot/localization/Localization.java)：质量选择、策略/指标记录、分策略过滤与航向融合；保持无关定位规则和初始化权限。
- [RobotContainer.java](../../src/main/java/frc/robot/RobotContainer.java)、[Robot.java](../../src/main/java/frc/robot/Robot.java)：只在需要时接入地图叠加与 Telemetry；维持周期顺序。
