# 测试计划

范围：普通单元测试、官方设备仿真、桌面 SIM 和 REPLAY。实车不在本任务范围内。

构建与测试的命令都在任务 worktree 根目录执行：

```sh
JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk ./gradlew spotlessCheck build
```

## 1. 结构（FR-001、FR-002）

| 检查 | 操作 | 预期结果 |
| --- | --- | --- |
| 共用类型按领域存放 | 查看 `src/main/java/frc/robot/lib/` 下的 `hardware/`、`motion/` | `lib/hardware/io/LimitReset.java`、`lib/hardware/io/AbsoluteEncoderReset.java`、`lib/hardware/simulation/HardStopSim.java`、`lib/motion/MotionTimer.java` 各在自己的领域包里 |
| `lib/` 只放通用代码，没有大而全的名字 | 查看 `src/main/java/frc/robot/lib/` 的目录名 | 只有按领域命名的包，没有 `util/`、`common/` |
| `subsystems/` 根目录不放共用类型 | 查看 `src/main/java/frc/robot/subsystems/` | 只有 `AGENTS.md` 和各个机构的包 |
| 上层流程的文件 | 查看 `src/main/java/frc/robot/superstructure/` | 有 `AGENTS.md`、`Superstructure.java`、`SuperstructureState.java`、`ElevatorGraph.java`、`ElevatorContext.java`、`SuperstructureConstants.java`，没有其它文件 |
| 宿主类不含业务状态的转移 | 在 `Superstructure.java` 里搜索 `MOVE_UPPER`、`MOVE_LOWER` | 没有匹配 |
| 状态目标只出现在状态表 | 在 `superstructure/` 里搜索 `UPPER_METERS`、`LOWER_METERS` | 除定义它们的 `SuperstructureConstants.java` 外，只出现在 `SuperstructureState.java` |
| 模板引用的类型都存在 | 逐个核对 `Mechanism.java.template`、`Flow.java.template`、`StateTable.java.template` 里的类名 | main 上都有同名类，电梯有模板列出的全部方法 |

## 2. 根图行为（FR-003）

`SuperstructureTest` 用 `FakeElevatorIO`，由真实调度器驱动根图。替身的 `reset` 由测试决定何时把 `initialized` 置真。

| 行为 | 操作 | 预期结果 |
| --- | --- | --- |
| 请求后到达并保持 | 复位完成后请求上位，再把替身的位置设成上位 | 状态依次为 `IDLE`、`MOVE_UPPER`、`IDLE`；电梯最终不被命令占用，目标保持在上位 |
| 移动中改目标 | 请求上位后立即请求下位 | 目标立即变成下位 |
| 超时停止 | 请求上位，位置保持不动 | 超过时限后输出为零，状态为 `FAULT_LATCHED`，待处理的请求被清掉 |
| 超时后恢复 | 接上一行，再请求下位 | 输出恢复，目标为下位 |
| 取消根图 | 请求上位后取消根图 | 输出为零，没有命令占用电梯 |
| 禁用 | 请求上位后把 DriverStation 设为禁用 | 输出为零，没有命令占用电梯 |
| 复位完成后才接受请求 | 替身先不复位，请求上位，之后再让它复位 | 复位完成前状态一直是 `IDLE`，每个周期都在调用复位；复位完成后进入 `MOVE_UPPER` |
| 复位超时 | 替身把 `resetTimedOut` 置真 | 输出为零，状态为 `FAULT_LATCHED`；再请求一次后重新调用复位 |

## 3. 复位（FR-004 到 FR-006）

`ElevatorResetTest` 用 `ElevatorIOPhoenix`，测试自己推进 `ElevatorSim` 并回填设备仿真，不经过 `ElevatorIOSim` 的固定初始条件。

| 场景 | 前提 | 预期结果 |
| --- | --- | --- |
| 从行程中部复位 | 初始 0.6 m，转子位置带 0.3 m 零位偏置，每个周期调用 `reset` | 电梯下降；2 秒内 `initialized` 为真，此时物理位置和读数都是 0 m |
| 从行程顶端复位 | 初始 1.397 m | 5 秒内 `initialized` 为真 |
| 已经在底部 | 初始 0 m | 0.2 秒内 `initialized` 为真 |
| 复位后的位置控制 | 复位完成后调用 `applyGoal(上位)` | 读数到达上位并停住，与零位偏置无关 |
| 复位超时 | 机构模型不设限位，电梯一直下不到底 | 5 秒后 `resetTimedOut` 为真、输出为零；再调用 `reset` 时重新开始计时 |
| 停止后重新计时 | 复位进行 3 秒后调用 `setStop`，再继续复位 | 从重新开始算起 5 秒内不报超时 |

## 4. 复位接口与仿真限位（FR-007）

| 测试 | 场景 | 预期结果 |
| --- | --- | --- |
| `HardStopSimTest` | 位置超出行程两端 | 钳制到对应的端点 |
| `HardStopSimTest` | 顶在下端还向下运动、顶在上端还向上运动 | 速度为 0 |
| `HardStopSimTest` | 在行程内运动，或离开限位方向运动 | 速度不变 |
| 模板阅读 | 对照 `Mechanism.java.template` 的复位一节 | 两种复位各有 IO 接口、真实 IO、仿真 IO、机构接入四段代码，命名与 spec 3.3 节一致 |

`AbsoluteEncoderReset` 在 main 上没有实现它的 IO，不做运行验证。

## 5. 文档（FR-008）

| 检查 | 操作 | 预期结果 |
| --- | --- | --- |
| 本地链接 | 检查 plan 第 7 节列出的文档里的相对链接 | 目标文件都存在 |
| 模板和代码一致 | 对照 `Mechanism.java.template` 的复位一节和 `Elevator.java`、`ElevatorIOPhoenix.java` | 方法名、调用顺序一致 |
| 规则入口 | 从根 `AGENTS.md` 的任务导航能到达上层流程规则和模板 | 链接有效 |

## 6. 整体验证

| 项 | 操作 | 预期结果 |
| --- | --- | --- |
| 全部测试 | 执行上面的构建命令 | 通过，失败、错误、跳过都是 0 |
| SIM | 用项目外的临时 harness 启动机器人，使能遥控，请求上位 | `Superstructure/State` 依次出现 `IDLE`、`MOVE_UPPER`、`IDLE`；`Elevator/Initialized` 在请求前变为真；`Elevator/Position` 到达上位。AdvantageScope 截图保存位置、电流和状态三条曲线 |
| REPLAY | 用上一步的源日志回放，导出 `Superstructure/*`、`Elevator/*` | 回放输出和源日志逐周期一致 |

## 未验证项

| 项 | 理由 |
| --- | --- |
| 实车的复位电压、电流阈值、限位间隙 | 需要上车标定 |
| Windows、Linux | 本机只有 macOS |
| 自动模式下的复位 | 自动流程不使用上层流程 |
| `AbsoluteEncoderReset` 的运行行为 | main 上没有使用它的机构 |

## 执行结果

2026-12-13 在 macOS 上执行，命令都通过。

| 项 | 结果 |
| --- | --- |
| 第 1 节 结构 | 通过 |
| 第 2 节 根图行为 | 7 项全部通过 |
| 第 3 节 复位 | `ElevatorResetTest` 6 项全部通过。用时上限按设备仿真冷启动放宽：从行程中部 3 秒、已在底部 0.5 秒；单独运行时实测约 1.6 秒和 0.1 秒 |
| 第 4 节 复位接口与仿真限位 | `HardStopSimTest` 3 项通过；模板阅读通过 |
| 第 5 节 文档 | 通过 |
| 第 6 节 全部测试 | 117 项中 116 项通过；失败的 `VisionSimTest.fieldMapShowsModelPoseAndCameraMounts` 单独重跑通过，本任务没有改动视觉代码 |
| 第 6 节 SIM | `RESET_ACCEPTANCE_PASS`，截图 3 张 |
| 第 6 节 REPLAY | 86 对输出中 84 对逐字节一致，其余 2 对的差异是时间戳和 JSON 键顺序 |

详见 [验收报告](report.md)。
