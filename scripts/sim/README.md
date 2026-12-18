# 在桌面模拟驾驶站和手柄

在 Java 桌面仿真进程内，使用对应年度的 WPILib 模拟联盟、模式、使能和手柄。机器人程序提供模式选项、手柄绑定和业务行为。这个目录不启动机器人，也不判断机器人做得对不对。

## 移植到另一个项目

把 [common/SimDriver.java](common/SimDriver.java) 和下表中匹配的实现加入桌面仿真源集。两套 WPILib 分开编译，保留 `sim` 包名。其他年份需要适配并验证。

| 年份 | 实现 | 用法和自测 |
| --- | --- | --- |
| 2027 | [SimDriver2027](wpilib2027/SimDriver2027.java) | 用模式和已注册的 OpMode 名称选择，拒绝重名和 Utility。Gamepad 用按钮读十字键。[SimDriver2027Test](tests/SimDriver2027Test.java) 另需 JUnit 和桌面 JNI。 |
| 2026 | [SimDriver2026](wpilib2026/SimDriver2026.java) | Xbox 用 POV。选项传空串，项目自行处理自动选择器。[DriveExample](wpilib2026/DriveExample.java) 可在 2026.2.1 桌面环境用 `-ea` 运行并读回输入。 |

在桌面 HAL 初始化后创建对应的驱动，保持单一输入源。

1. 禁用时用 `select` 选联盟、模式和选项。用 `pad(0, Pad.CENTER)` 回中，以 `send(false)` 提交。
2. 确认选项和输入就绪后，每个周期先为各端口设置完整的 `Pad` 状态，再调用一次 `send(true)`。轴值保留原始方向。用 `Pad.UNPLUGGED` 模拟拔出。
3. 结束时回中，`send(false)` 禁用，最后 `detach()`。断开后停止发包。

新增外设时用相应年度的官方仿真 API。只有跨年度共用的输入含义才进入 `SimDriver`。项目的操作步骤、判据、日志和构建接线留在使用方。
