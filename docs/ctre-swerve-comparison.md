# CTRE 集成说明

当前真实底层保留 corvus 生成的 `TunerConstants.TunerSwerveDrivetrain`。PhoenixConfiguration 依据选中 profile 创建原生模块配置；Drive 是 Commands v2 唯一底盘 Subsystem。

生成输入/原始输出/工具校验和保存在 `generation/ctre/`。机械接入修改为移除示例 CommandSwerveDrivetrain import 和 factory，并把包名改为 frc.robot；生成底盘类与官方设备接口保留。

相比初始快照实现，本轮增加原始高频批次、缓存转数/时间质量、Localization 重算和 PathPlanner 四轮目标适配。Phoenix 内部位姿保留诊断，上层不再把它作为控制位姿。

所有桌面 SIM 默认使用独立 PhysicsWorld。macOS 不加载 Phoenix native swerve；Windows/Linux 仅在明确执行 `./gradlew phoenixSmoke -Pprofile=6766-A` 时跑 vendor 原生烟测，本次未运行这些平台。

完整迁移与已验证边界见 [迁移记录](plans/migration.md) 和 [报告](../specs/20261130-season-starter/report.md)。
