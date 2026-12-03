# 实施依据

> 历史调研。场地来源与装配依据保留，旧生成与检查入口已由 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 替代。

用户要求 field/ 引入 Assembly、RobotContainer 必需装配、视觉不再包装场地，具体场地耦合集中在 field/。

现有 [ControlsAssembly](../../src/main/java/frc/robot/controls/ControlsAssembly.java)直接返回组件，作为装配风格依据。WPILib 原生 Field 已提供尺寸、标签、完整三维位姿查询，PhotonPoseEstimator 和 VisionSystemSim 也直接接收它。

原 VisionField 只复制尺寸与标签；VisionAssembly.Built 的附加场地结果也无独立用途。删除两层包装后无需新增模型或接口。

原 Field 具有可变原点，因此所有消费者只查询，禁止 setOrigin；布局选择由 [FieldConstants](../../src/main/java/frc/robot/field/FieldConstants.java)唯一维护。原自动的 mirrorY 行为保留，由 [FieldTransforms](../../src/main/java/frc/robot/field/FieldTransforms.java)提供。
