# 6766 / 2027 起始工程

用户于 2026-11-30 确认根目录 `2027-starter-plan.md`，授权按方案实施。本地文档交付，无需飞书；不涉及提交、推送或真实机器人部署。

要求：WPILib 2027 alpha-8 / Java 25，Commands v2，Phoenix Swerve，Choreo + PathPlanner generator，PhotonVision，AdvantageKit，CANdle。以主控队号选择两台机器人的 profile，再按 REAL / SIM / REPLAY 构造 IO。第二队号未提供，必须可配置且不能虚构。

控制周期 100 Hz；CAN FD 250 Hz 原始里程计。定位与相机输入可回放，原生位姿只作对照。保留四项基础能力：当前/历史查询、恒速度预测、DriveToPose、DriveWithHeading。复杂 Tag 目标、最近目标选择、寻路及二阶预测延期。

交付包含完整物理仿真、独立真值、手柄与自动执行、标定路径、故障注入、灯效任务/效果/颜色、日志分析及 AI 文档导航。实际硬件标定默认关闭，仿真通过不等于实车通过。
