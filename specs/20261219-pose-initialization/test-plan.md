# 测试计划

## r1–r2

在 macOS arm64、Java 25 上执行 `./gradlew spotlessCheck build simChecks`。整车场景用 `./gradlew simAcceptance -Pscenario=名称`，逐次检查新源日志。

- FR-1 在 `VisionTest` 对照两种先到的单标签解，再送同一位姿的多标签。初次只融合，随后完整恢复位置和航向。
- FR-2 使用 `DrivePoseEstimatorTest` 覆盖启动状态、失联、旧帧、显式重置和视觉变旧。既有辅助测试须保持通过。r2 增加运行中缺样后单标签、偏远多标签、接近多标签、设备复位和旧曝光的对照。同时验证主循环错过空批次时仍检查相邻采样间隔，禁止在缺口上插值。复测 r1 失败输入。
- FR-3 整车 `teleop` 验证定位、接管和断连，`straight` 验证显式重置。检查 `RobotState/Pose/Precise` 与 Quality、Healthy、控制结果。

依[验收操作](../../docs/guidance/acceptance.md)用原生 REPLAY 重算，核对关键输出与调度事件的时刻、顺序和字段。区分仿真真值和回放输出。其他平台与实车不在本轮验证范围。

## r3 增量与回归

- **FR-1** 在 FrameObservationSolverTest 用真实 JNI、理想投影和有偏历史航向验证自由解。检查歧义、面积、距离、角点、姿态、缺少内参、求解失败、多个目标、旧策略与航向独立性。与已有约束解、MultiTag 对照。
- **FR-2** 在 DrivePoseEstimatorTest、VisionConvergenceTest 和 VisionTest 复现冷启动到持续一致，用优质单标签、普通 PnP、辅助解、多标签分别验证。检查帧数和时间边界、同一曝光不重复计数、倒序、过期、间断、冲突、移动中的延迟与角度跨 ±180°。使能后只确认，不跳变或自动重启对位。
- **FR-3** 检查缺样、重启、失联、显式重置、禁用初始化和旧记录兼容。运行 Vision、Drive、PoseState 与驾驶相关测试及 `./gradlew spotlessCheck build simChecks`。按上述流程验证 teleop、straight，新日志回放对照，核对确认来源与 Precise。用当次 AdvantageScope 截图记录可见行为。只有普通测试覆盖的分支单列，不用标准场景冒充冷启动测试。
- 对照实施计划走读解算质量和许可入口，检查检测线、自动起点、手柄及设备边界保持原状。实车、Windows 和 Linux 未纳入本次桌面验收。

补充单标签整车复测，用现有驾驶脚本改变起点，不改相机或控制链。执行 `./gradlew simAcceptance -Pscenario=teleop "-Dfrc.sim.pose=12.5,2,-40" "-Dfrc.sim.seed=6766"`。核对放行前的原始帧与 Tag ID、后相机 Decision 和两次辅助起止。若场地布局或相机配置改变，须从日志重新核实可见标签。

## r4 结构和同曝光回归

- 通过 `Vision → Drive → PoseState` 传入 5 次间隔 80 ms 的曝光。第 5 次多标签同时吻合与偏移 30 cm 时，交换相机次序都不放行。两台一致时放行。五次单、多标签同曝且一致，两种次序均按多标签放行。同类同曝不能重复计数。覆盖快速复核、禁用播种、冲突后重计、已确认状态和非独立帧。
- 复跑解算 JNI、旧帧回放结构、定位重置与失效、辅助退出测试及 `./gradlew --offline spotlessCheck build simChecks`。复跑默认遥控、上述单标签起点遥控和直线整车场景并原生回放，比较关键输出与事件，保留当次 AdvantageScope 截图。旧日志抽样验证。其他场景按回归范围补充。
- 按计划两个问题检查目录、生产入口与调用顺序，说明可读性取舍及未变化位置。核对差异、测试名、链接、截图及 PR 分支。平台与实车范围同 r3。
