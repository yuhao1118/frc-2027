# 技术设计 r1

1. 在 subsystems/power 以普通类、不可变配置、Assembly 和 IO 适配 org.wpilib。真实 IO 记录连接、电压、总电流与控制器备用电压，关闭时释放设备。SIM 用 BatterySim 和已注册负载估值，不写全局电压；REPLAY 空 IO。无有效电压时进入 CRITICAL 并告警，离线不采用陈旧电流。
2. RobotContainer.beforeScheduler 在底盘输入更新后、调度前调用管理器，使用注入时钟。Power/Inputs 记录原始量，Power 下记录状态、预算、请求、分配、比例与告警。共享结果通过 robotstate/PowerState 每周期发布一次，底盘只读。旧日志缺整个输入表时保持原驾驶行为并标识缺失。
3. 各条件独立连续计时：低于 10.2 V 达 0.3 s 优先进入 CRITICAL；低于 11 V 达 0.5 s 或高于 264 A 达 1 s 进入 CONSERVE。高于 11.6 V 且有效电流低于 240 A（离线仅看电压）持续 2 s 恢复一级，每级重新计时。
4. NORMAL 全量，CONSERVE/CRITICAL 分别使用 240 A 的 60%/35%。按优先级分组，同级按需求比例分配，ESSENTIAL 单独保障各自不超过需求的底线；若底线总和超预算则按底线同比降额并告警。零请求比例为 1。
5. 底盘按实测速度估算需求，沿用源 120 A 满载、35 A 底线。Drive.runVelocity 在原限速后、generator 前对平移和旋转统一缩放，保留原电压参数、停车优先级、单次离散化与轮力输出。更新架构和日志说明。
