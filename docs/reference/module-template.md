# 新机构模板

新机构拥有自己的机构类（实现 `Mechanism`）、不可变模块配置（*Config）和 IO。真实与仿真设备通过模块 *Assembly 装配，回放 IO 留空，由 Logger 恢复输入；命令通过 `requirements()` 声明占用机构。

以电梯为例，按下面六个文件分工。先定机构单位和设备边界，再按需要选用复位或到位判断。只有流程关心的状态才需要对外提供查询。

| 新文件 | 参考实现 | 从哪里看起 |
| --- | --- | --- |
| `XxxConfig.java` | [ElevatorConfig](../../src/main/java/frc/robot/subsystems/elevator/ElevatorConfig.java) | 设备编号、机构单位、行程和到位参数 |
| `XxxIO.java` | [ElevatorIO](../../src/main/java/frc/robot/subsystems/elevator/ElevatorIO.java) | 每拍记录的输入，以及机构能发出的请求 |
| `XxxIOPhoenix.java` | [ElevatorIOPhoenix](../../src/main/java/frc/robot/subsystems/elevator/ElevatorIOPhoenix.java) | 设备配置、单位换算、闭环请求和反馈 |
| `XxxIOSim.java` | [ElevatorIOSim](../../src/main/java/frc/robot/subsystems/elevator/ElevatorIOSim.java) | 继承真实 IO，借出同一批设备的模拟端 |
| `XxxAssembly.java` | [ElevatorAssembly](../../src/main/java/frc/robot/subsystems/elevator/ElevatorAssembly.java) | 按模式建立 IO，交给机构持有。只有 SIM 返回模拟端 |
| `Xxx.java` | [Elevator](../../src/main/java/frc/robot/subsystems/elevator/Elevator.java) | 从 `moveTo` 追到复位、实际可运动时间、稳定到位和故障停车 |

在 [RobotContainer.create](../../src/main/java/frc/robot/RobotContainer.java) 接线。SIM 把端口交给[车型装配](../../simulation/robots/combat-a/java/combata/installation/MotorWiring.java)，由同一 5 ms 设备时钟推进。机构不读取模型真值，详见[仿真边界](../../src/main/java/frc/robot/subsystems/AGENTS.md#仿真边界)。

## 接入步骤

| 接入步骤 | 修改位置 | 完成条件 |
| --- | --- | --- |
| 1 · 定义参数和 IO | 新模块包、模块 *Config | 单位/标定状态明确，IO 只读传感器和写设备。共用开发规则见 [子系统 AGENTS](../../src/main/java/frc/robot/subsystems/AGENTS.md)（目录与职责、周期与运行模式）；若拟用 CTRE 电机，按设备文档节规则从当前任务 worktree 根 Read 完整 [CTRE 电机使用手册](../guidance/ctre-motor-best-practices.md) 再定义 IO |
| 2 · 装配 | 模块 *Assembly、RobotContainer | 实车代号创建真实设备，SIM 把厂商模拟端交给[车型装配](../../simulation/robots/combat-a/)，REPLAY 不建设备 |
| 3 · 排周期 | beforeScheduler 的输入阶段和 afterScheduler 的输出阶段 | 记录一次输入后再执行控制，需响应配电的机构在档位发布后调用 writeOutputs() |
| 4 · 基础命令与上层流程 | 机构类的基础命令与状态查询、`superstructure/` 的根图、`controls/ControlBindings` | 机构提供基础命令和状态查询，每周期怎么动写在命令里；上层流程只组装这些命令，状态和转移写在流程文件（`XxxGraph`）里（见[上层流程模板](superstructure-template.md)）；按钮绑定只提交请求 |
| 5 · 验证 | 普通测试及模块闭环 | 禁用、断连、超时、复位和同日志回放可复现 |

需要的其他模块能力通过接口/供应者传入；机构 IO 不读取底盘、按钮或全局容器。目标、反馈和实际输出分别记录，进度完成不自动替代到位判断。

**接手标定时能否找齐证据？** 从生产入口走一个典型动作，核对下一位队员能否找到怎样发起和停止、参数来源与单位、反馈和独立实测怎样对照、怎么复测。比如滚筒只记了电压请求，就无法由此确认转速或收球成功。缺口在相关实现或说明中指出即可。[标定指南](../guidance/calibration.md)按实际控制方式选步骤，沿用机构自己的命名，无需给 Skill 登记新机构。

### CTRE 机构的供电

参照 [ElevatorIOPhoenix](../../src/main/java/frc/robot/subsystems/elevator/ElevatorIOPhoenix.java) 和上面的接线示例。新增 CTRE 机构时，按以下步骤接入供电和诊断。

1. 装配时为现有电机创建 `TalonFXPower`。所有信号设频与总线优化完成后，调用 `finishSetup(limitWriter)`。全车共用一个 `TalonFXLimitWriter`，只有容器负责创建和关闭它。
2. 机构的输入类继承 `TalonFXPower.Inputs`，构造时传电机台数。IO 批量刷新后每台调用一次 `readInputs(inputs, index)`，主从各占一项。保持原有反馈和健康判据。机构在 `Logger.processInputs` 后汇总实测值，装配时把 `mechanism::powerUsage` 交给 PowerManager。
3. 机构 `writeOutputs()` 读取本周期的 `PowerState`，按本地 Config 把档位转成上限。IO 调用每台电机的 `setSupplyLimit(cap)`，空值恢复原配置。成功后相同目标自动去重。失败后的有限重试由写入端负责，机构无需自行计数或延时。只改某个档位的限额时，改机构 Config 即可。
4. 按输入数组顺序在机构里定义电机位置名。`limitReadIssues()` 调用 `inputs.limitReadIssues("ELEVATOR", MOTOR_NAMES)`（换成本机构名）。在容器构造时把 `mechanism::limitReadIssues` 加入 `HealthState` 的来源列表。[启动限流故障](logging.md#启动限流故障)只用于显示，独立于运动故障判定。

### 复位与仿真

有限行程的机构（行程两端有硬限位）上电后先复位，位置读数才可信。判定、计时和写入零点的逻辑在 `lib/hardware/reset/` 的复位类里（堵转复位 `LimitReset`、绝对编码器复位 `AbsoluteEncoderReset`），机构按设计选一种，由真实 IO 实现 `PositionReset.Device` 并接入；复位由机构的基础命令每个周期推进，复位完成前不下发目标，复位超时按故障处理。对照 [ElevatorIOPhoenix](../../src/main/java/frc/robot/subsystems/elevator/ElevatorIOPhoenix.java) 的 `reset`、`setStop` 和 `updateInputs`，再看 [ElevatorResetTest](../../src/test/java/frc/robot/subsystems/elevator/ElevatorResetTest.java) 如何验证中止、重启和超时。仿真从不在复位起点的位置开始，并给位置读数加零位偏置，每次仿真都会经过复位。

SimIO 产生道具状态/局部位姿时，在 RobotContainer 装配 `GamePieceState.Source`（anchor 从已记录机构输入算挂点位姿，localPieces 从 SimIO 简化逻辑算局部位姿），visualizer 做 robot→field 一次变换后发布到 `RobotState/GamePieces/<key>`。详见 [坐标配置](coordinates-config.md) 的「道具可视化坐标」和 [日志契约](logging.md) 的 `RobotState/GamePieces/<key>` 行。

Config 用普通不可变 Java 数据，固定工厂不添加通用参数扫描或 JSON 往返。设备输入在 IO 边界检查一次；回放恢复原始输入，不恢复项目自定义配置。采用厂商代码生成时直接消费标准产物，不复制第二套硬件参数。
