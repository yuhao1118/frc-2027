# 测试计划

在 macOS arm64、Java 25 上执行 `./gradlew spotlessCheck build simChecks`。整车场景用 `./gradlew simAcceptance -Pscenario=名称`，逐次检查新源日志。

- FR-1 在 `VisionTest` 对照两种先到的单标签解，再送同一位姿的多标签。初次只融合，随后完整恢复位置和航向。
- FR-2 使用 `DrivePoseEstimatorTest` 覆盖启动状态、失联、旧帧、显式重置和视觉变旧。既有辅助测试须保持通过。r2 增加运行中缺样后单标签、偏远多标签、接近多标签、设备复位和旧曝光的对照。同时验证主循环错过空批次时仍检查相邻采样间隔，禁止在缺口上插值。复测 r1 失败输入。
- FR-3 整车 `teleop` 验证定位、接管和断连，`straight` 验证显式重置。检查 `RobotState/Pose/Precise` 与 Quality、Healthy、控制结果。

依[验收操作](../../docs/guidance/acceptance.md)用原生 REPLAY 重算，核对关键输出与调度事件的时刻、顺序和字段。区分仿真真值和回放输出。其他平台与实车不在本轮验证范围。
