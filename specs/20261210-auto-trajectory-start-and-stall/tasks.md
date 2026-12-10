# 实施任务

- [x] FR-001、FR-003：`Drive.resetPose` 调用 `io.resetPose`；`DriveIOSim.resetPose` 搬模型，不改变陀螺仪读数；模型位姿和航向一起发布，摆放与物理推进交错时不写出错误位姿。
- [x] 仿真视觉：摆放后丢弃按旧位置渲染的已发布帧（`DriveIOSim.placements()` → `VisionSimProducer`）。
- [x] 单元测试：`DriveIOSimTest` 新增「重置位姿后模型到位、陀螺仪读数连续」和「重置后估计航向正确」两个用例；`VisionSimTest` 新增「摆放后旧位置的帧不再交付」；`nativeAdvanceAndModuleTargetsProduceTracking` 改为等新鲜样本。
- [x] FR-004：同步 spec「影响范围」一节列出的文档。
- [x] 按 [test-plan.md](test-plan.md) 验证并记录结果。
- [x] 核对最终 diff 与 spec，把结果写回 spec.md 第 5 节，交用户 review。
