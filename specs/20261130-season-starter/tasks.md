# 实施任务

- [x] 核对批准方案与 Houston 只读参考，验证 Java 25 / alpha-8 / 固定 vendor。
- [x] 迁移 frc.robot，重新执行官方 corvus，保存输入/原始输出/校验和。
- [x] 两套不可变 profile、静态队号映射、IOFactory、未知身份/未标定硬件阻止运动。
- [x] 原始高频样本、时间质量、Localization、历史与 SE(2) 预测、多相机逐帧融合。
- [x] PathPlanner generator 四轮目标与单一轮力前馈、Phoenix 原生 request 适配。
- [x] Choreo 生命周期、连续/停点、事件、暂停恢复/取消、DriveToPose、DriveWithHeading。
- [x] 手柄、标定电压与轮径测量入口、CANdle IO/Sim、任务仲裁与装饰器。
- [x] 独立轮力物理、传感器/相机模型、故障注入，300 次闭环验证。
- [x] 两台原始日志确定性回放与融合参数重算；完整 Robot auto/manual 回放。
- [x] 完整 100 Hz Robot 性能、禁用/手柄断连、日志队列检查。
- [x] 原生 WPILOG 分析、参数/区间/视觉/采样统计、AdvantageScope JSON 与实际数据图。
- [x] SystemCore Java/JNI 离线归档与 AArch64 库检查；Windows/Linux 烟测入口编译。
- [x] README/AGENTS/架构、模块规则、坐标/日志/标定/调参、模板、Spec 与双轮文档复查。

实际结果以 [report](report.md) 和 `validation/` 为准。普通测试 45 项，300 次批量场景含
296 次 SUCCESS 和 4 次预期断连 FAULT；四份完整 Robot 仿真和原生回放各 3000/3001 周期。

设备待测已独立列入报告：第二队号、轮径/编码器/耦合/增益、相机内外参/匹配软件、
真实 DAQ/时间/CAN、SystemCore 周期、CANdle 原生动画恢复、地毯精度与 Windows/Linux
Phoenix 烟测。本次没有部署、提交或推送，仿真不代表上述实车项目已验收。
