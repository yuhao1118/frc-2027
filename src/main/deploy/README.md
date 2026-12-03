# 部署资源

主机器人队号为 6766。
视觉识别与定位用 WPILib 内置 `Fields.FRC_2026_REBUILT_WELDED`（2026 Rebuilt welded，16.541×8.069 m，32 标签），2027 官方场地发布后替换。`fields/practice.json` 为旧的 16×8 m 练习墙标签布局，保留作序列化夹具，不再是活动布局。
`choreo/` 保存 .chor 源项目、六种标定路径和原贴墙 visionBlindSpot 退化路径。
`pathplanner/` 保存相同 profile 的动力学导出，供核对；不是已配置的 GUI 自动程序。

轨迹由 `tools/generate_trajectories.py` 生成，原始模型由 `./gradlew exportModels` 导出。
模型变化后重生成并验证，正式 GUI 路径需重新纳入模型/字节清单。
SystemCore 资源目录为 `/home/systemcore/deploy`，日志为 `/home/systemcore/logs`。
