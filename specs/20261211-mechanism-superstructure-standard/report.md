# 验收报告

分支 `refactor/mechanism-superstructure-standard`，基线 `main` `39cc5b6`，spec r6（用户 2026-12-11 确认「开始实现」）。提交五个：

| 提交 | 内容 |
| --- | --- |
| `e6fc3c8` | `lib/motion/MotionTimer` 和电梯的标准查询 |
| `6526be0` | 上层流程重组为宿主类、状态表、流程、上下文、数值 |
| `ae9e4e7` | 复位：接口、电梯堵转复位、宿主类接入、仿真 |
| `68dd520` | 机构模板、上层流程模板和文档同步 |
| `0439291` | 修正：读数确认新零点后才报告复位完成 |

## 最终行为

- **机构标准查询**：电梯提供 `applyGoal`、`atTarget`、`startMotion`、`tickMotion`、`motionTimedOut`，计时在 `lib/motion/MotionTimer`。`moveTo`、`stop`、`atGoal` 删除。
- **上层流程**：`superstructure/` 有宿主类 `Superstructure`、状态表 `SuperstructureState`、流程 `ElevatorGraph`、上下文 `ElevatorContext`、数值 `SuperstructureConstants` 和 `AGENTS.md`。每个状态命令按“测量 → 判断完成条件 → 写目标”运行；宿主类内置停止状态和故障转移。
- **复位**：`lib/hardware/io/LimitReset`、`AbsoluteEncoderReset` 两个接口，`lib/hardware/simulation/HardStopSim`。电梯 IO 继承 `LimitReset`：朝底部限位输出 −1.5 V，定子电流达到 15 A 且速度低于 0.05 m/s 并持续 0.1 秒判定顶住，把底部记为行程下限；读数确认后报告复位完成。复位超过 5 秒报超时。上层流程在复位完成后才接受请求，复位超时按故障处理。
- **仿真**：电梯从 0.6 m 开始，转子读数带 0.3 m 零位偏置；复位经过真实 IO 和 CTRE 官方设备仿真完成，堵转电流由官方仿真算出。
- **模板与文档**：`Mechanism.java.template` 和 main 上的电梯一致，末尾是两种复位的完整代码；新增 `StateTable.java.template`、`Flow.java.template`、`superstructure-template.md`、上层流程规则；相关文档已同步。

## 验证

环境：macOS，JDK 位于 `~/wpilib/2027_alpha5/jdk`。

| 项 | 操作 | 结果 |
| --- | --- | --- |
| 格式 | `./gradlew spotlessCheck` | 通过 |
| 全部测试 | `./gradlew spotlessCheck build`，共两次 | 第一次 117 项中 3 项失败：底盘的 `DriveIOSimTest.nativeAdvanceAndModuleTargetsProduceTracking`，以及 `ElevatorResetTest` 的两项（冷启动时序，见“偏差”第 4 条）。修正后第二次 117 项中 1 项失败：`VisionSimTest.fieldMapShowsModelPoseAndCameraMounts`（场地地图上的相机数量），单独重跑通过；本任务没有改动视觉代码 |
| 复位单元测试 | `ElevatorResetTest`，6 项，走 `ElevatorIOPhoenix` 和官方设备仿真 | 全部通过：从行程中部带零位偏置复位后读数为 0；从顶端、从底部复位的用时；复位后位置控制到达 1.10 m；下不到底时超时；停止输出后超时重新计时 |
| 其它单元测试 | `ElevatorQueriesTest` 3 项、`HardStopSimTest` 3 项、`SuperstructureTest` 7 项、`RobotContainerTest` 9 项 | 全部通过。原有五项根图行为保留，新增“复位完成后才接受请求”“复位超时后新请求重新复位” |
| 结构检查 | 查看 `lib/motion`、`lib/hardware/io`、`lib/hardware/simulation`、`superstructure/` 的文件；在宿主类里搜索业务状态名 | 文件与 spec 3.1、3.2 节一致；宿主类里没有 `MOVE_UPPER`、`MOVE_LOWER`；上下位高度只出现在数值和状态表里 |
| 文档链接 | 检查改动过的 15 份文档里的本地链接 | 全部有效 |
| SIM | 项目外的 harness 启动真实 `Robot`，遥控使能，先不按键，再按十字键上、下 | `RESET_ACCEPTANCE_PASS`。日志显示：读数从 0.90 m 开始（物理 0.6 m 加 0.3 m 零位偏置），以 −1.5 V、−12.2 A 下降；到底后 `Elevator/Initialized` 变为真，读数 0.001 m；等待状态保持 0.30 V、11.4 A；状态依次为 `IDLE`、`MOVE_UPPER`、`IDLE`、`MOVE_LOWER`、`IDLE`，上位 1.101 m，下位 0.186 m |
| REPLAY | `AKIT_LOG_PATH=<源日志> ./gradlew run`，用 `scripts/wpilog_query.py replay-compare` 比对 | 86 对输出中 84 对逐字节一致。`Console` 的差异是时间戳；`Scheduler/Events` 的差异只是 JSON 键的顺序，按内容比较 6 行全部相同。`Superstructure/*`、`Elevator/*` 全部一致 |
| AdvantageScope | 用应用自己的消息接口打开日志并截图 | 3 张截图：复位过程、到达上位、到达下位，见下方路径 |

SIM 的源日志、回放日志、harness 和截图在任务 worktree 的 `.trae/evidence/mechanism-superstructure-standard/`（该目录不进版本管理）：

- `advantagescope-reset.png`：光标在 +2.2 秒，电梯正在下降。位置曲线从 0.90 m 降到 0；`Initialized` 条带在约 +3.3 秒由 false 变 true；状态条带在这之后仍是 `IDLE`
- `advantagescope-upper.png`：光标在 +5.9 秒，位置 1.1017 m，状态 `IDLE`，定子电流 11.86 A
- `advantagescope-lower.png`：光标在 +8.0 秒，位置 0.2017 m，状态 `IDLE`，定子电流 11.86 A

截图里位置、定子电流（右侧轴）和两条状态条带都在同一张折线图上。截图和 AdvantageScope 的驱动脚本 `shot.mjs` 一起保存在上面这个目录。

## 与批准方案的偏差

行为和验收标准不变，以下四处是实施中的修正，随本报告提交确认：

1. **宿主类没有时钟参数**：`Superstructure(Elevator elevator)`。计时都在机构里，宿主类用不到时钟。
2. **等待状态的目标由状态表给出**：`SuperstructureState.targets(state, currentMeters)` 接收当前读数，等待状态返回当前高度。流程不需要为它登记目标来源，宿主类没有 `targetsFrom`。
3. **停止状态的出口**：停止状态的命令在收到新请求时结束，用 `whenComplete()` 回到等待状态。
4. **复位完成的判定**：实施中发现 `setPosition` 生效有延迟——设备仿真热的时候一个周期，冷启动约 0.1 秒。按原方案在 `setPosition` 的同时报告复位完成，宿主类会按带偏置的旧读数锁定等待状态的目标，读数修正后电梯会移向错误的位置。修正为：判定顶住后停止输出，读数与行程下限一致时才报告复位完成（提交 `0439291`）。`ElevatorResetTest` 的用时上限相应放宽到 3 秒和 0.5 秒，给设备仿真冷启动留出时间；单独运行时从行程中部复位仍是约 1.6 秒，已在底部约 0.1 秒。

提交拆成五个而不是四个：复位修正单独一个提交，模板提取是最后一个提交。

## 未验证

| 项 | 理由 |
| --- | --- |
| 实车的复位电压、电流阈值、限位间隙 | 需要上车标定；当前取值来自仿真 |
| Windows、Linux | 本机只有 macOS |
| `AbsoluteEncoderReset` 的运行行为 | main 上没有使用它的机构，只有接口和模板代码 |
| 自动模式下的复位 | 自动流程不使用上层流程 |

## 观察到但没有处理的现象

- 下位保持时读数停在 0.176 m，目标约 0.201 m，相差 2.5 cm，超过 2 cm 的到位容差。动作在 0.95 秒内完成，之后等待状态锁定当时的位置并保持。这是仿真里电梯在下部的闭环表现，改动前的代码用的是同一组增益，本任务没有调整。
- 下位、上位保持期间电流在 ±60 A 之间短时波动，出现在回零和到位的瞬间。

## 交付状态

等待用户 review。五个提交在任务分支上，没有合入 `main`，没有推送。
