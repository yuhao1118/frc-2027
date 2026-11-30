# 部署资源

`robots.json` 填写第二台真实队号，0 表示不注册；主机器人队号为 6766。
`fields/practice.json` 为 16×8 m 练习场 AprilTag 布局，不代表 2027 官方场地。
`choreo/` 保存两台 .chor 源项目、六种标定路径、原贴墙 visionBlindSpot 退化路径和清单。
`pathplanner/` 保存相同 profile 的动力学导出，供核对；不是已配置的 GUI 自动程序。

轨迹与 Java 索引由 `tools/generate_trajectories.py` 生成，原始模型由 `./gradlew exportModels` 导出。
模型变化后重生成并验证，正式 GUI 路径需重新纳入模型/字节清单。
SystemCore 资源目录为 `/home/systemcore/deploy`，日志为 `/home/systemcore/logs`。
