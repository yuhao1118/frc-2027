# 调参与故障定位

先看模型和输入质量，再调控制增益。只有轮组执行正常且定位可信时，反馈参数变化才能解释为控制器效果。

## 参数边界

| 调参项 | 默认与建议范围 | 保存位置/状态 |
| --- | --- | --- |
| 平移、航向反馈 KP | 5；建议 0.1–10，单位分别为 (m/s)/m、(rad/s)/rad | `Drive.TRANSLATION_KP` / `HEADING_KP`，未地毯实测 |
| 里程计 XY / yaw 过程参数 | 0.02 m / 0.01 rad，必须为正有限值 | FusionParameters，估计器过程噪声，不代表测量误差 |
| 视觉 XY / yaw 基础标准差 | 0.05 m / 0.15 rad，下限 0.03 m / 0.05 rad | FrameObservation，按 距离²/Tag数 增长；标准差是融合权重，非误差保证 |
| 到点策略 | 5 cm、2°、0.1 m/s、0.15 rad/s，稳定 0.15 s | DriveToPose.Options；自动收敛超时 1 s |
| 带载模块极速 | 官方生成示例 4.57 m/s，待测量 | CTRE `SpeedAt12Volts` 投影到 DriveModel；影响 PathPlanner torqueLoss，不能用驾驶限速代替 |

参数变更记录旧值、新值、测量依据、运行日志和复测结果。硬件参数从官方生成入口更新，控制参数改 Java；动力学参数变化后在官方 Choreo 重新求解路线。

## 诊断顺序

| 症状 | 先读什么 | 下一步 |
| --- | --- | --- |
| 目标速度没跟上 | RequestedVelocity、ExecutableVelocity、轮力、电压 | 请求已经受限时查路线/动力学配置；限幅不一定是电机失效 |
| 模块目标正常、实测偏低 | 模块误差、驱动电压/电流、连接 | 检查正向、轮径、增益、供电和摩擦 |
| 真值运动正常、估计偏离 | RawHeading、纯里程计、融合、视觉 Decision | 查轮径/耦合、时间偏差和视觉质量 |
| 自动满进度却失败 | Auto/Result、Assist/Result、速度与稳定计时 | 独立 TIMEOUT/FAULT 不允许当成功继续 |
| 灯效覆盖动作 | Lights/Regions/*/Source、RobotState/Pose/Quality | 健康警告/故障优先；检查任务租期与释放 |

回放可以比较相同输入下的定位和目标输出；控制参数改变后的实际运动要重新运行物理仿真或实车路径。诊断推测需要复现证据，不能直接写成根因。
