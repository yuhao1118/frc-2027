# 实施任务

Revision：r3；approved 2026-12-04（用户原话"批准 r3，交给 GLM 5.2 执行"）。

- [x] `subsystems/elevator/`：ElevatorIO、ElevatorConfig、ElevatorIOSim、Elevator（状态机 IDLE/MOVING/HOLDING/TIMEOUT + requestSequence + resetPending）、ElevatorAssembly、ElevatorDefault、RequestElevatorGoal（持 requirement）。
  - 容器注入 `BooleanSupplier enabled`（`RobotState::isEnabled`）与 `BooleanSupplier teleopPermitted`（`() -> RobotState.isTeleopEnabled() && controls.connected()`），引用只在容器边界，纯算法不读 `RobotState`。
  - `resetPending` 初值 `true`；`handleDisabled()` 置 `resetPending=true` 并走零电压出口。
  - `readInputs()` 在 `enabled` 首个周期、scheduler 之前消费 `resetPending`：`goalMeters=positionMeters; state=IDLE; pendingGoal=goalMeters; lastProcessedSeq=requestSequence; resetPending=false;`。
  - `ElevatorDefault.initialize()` 为 no-op（不 reset、不消费 `resetPending`）；`updateControl()` 不重复消费 `resetPending`。
  - 唯一电压出口受 `enabled`/`connected` 门控：`!enabled || !connected`→`setVoltage(0)`；`ElevatorDefault.end` 与 `handleDisabled` 走同一零电压出口。
  - harness 禁止直调 `requestGoal` 绕手柄。
- [x] `controls/`：DriverIOInputs 加 dpadUp/dpadDown；DriverIOGamepad 读 dpad；DriverControls 暴露快照。
- [x] `Robot.java`：configsFor 加 ElevatorConfig（SIM/REPLAY/combatA）；构造 RobotContainer 传配置；disabledInit 传递电梯 reset 信号。
- [x] `RobotContainer.java`：两构造器装配 Elevator；beforeScheduler 加 elevator.readInputs()；configureBindings 加 raw dpad onTrue(RequestElevatorGoal)；close() 关电梯。
- [x] `RobotContainerTest.java`：4 参注入构造器补 FakeElevatorIO/电梯；现有用例不回归。
- [x] FR-009,010,005：普通 JUnit——goal 钳制、状态机超时/转移(fake clock)、RequestSequence 单次。
- [x] FR-013：编译 `./gradlew build` 通过。
- [x] FR-013：项目外 feeder harness + 一次性 Gradle init 脚本（warmup/心跳/核实生产日志 DpadUp/Down + RequestSequence，不只看 raw getter/退出码；禁直调 requestGoal）。
- [x] FR-001..014：跑仿真取证据、画图、判定；首轮自然失败如实记录→改逻辑→复跑。
- [x] FR-014：写报告（Markdown → 自包含 HTML，inline SVG），记录各主体真实动作与人工介入，输出到主工作区 `.trae/elevator-autonomy-demo/`。
- [x] 核对最终 diff，完成 report.md，交用户 review（不合入 main、不推送、不动真车、保持 main f927585 干净）。

## 截图补充任务（用户澄清：报告图需 AdvantageScope 真实可视化截图，2026-12-04 追加）

r3 验收目标/阈值不变，不新审批。原仿真验收无需人工 GUI，不等于报告截图无 GUI——报告配图由 AdvantageScope 桌面应用实际操作截图。分工：GLM 负责实施/输入/运行/分析/写文/HTML 生成器改造；GPT 按用户新要求独立操作 AdvantageScope 并截图。

- [x] gen_html_final.py（/tmp 与 evidence 两份）：支持 Markdown `.jpg`/`.jpeg`/`.png` 以 base64 data URI 内嵌自包含 HTML，保留原 SVG inline 支持，布局自适应；缺失文件不写假占位图。
- [x] ascope-01-overview.jpg：已完成——GPT 在 AdvantageScope 打开最终 18-36-10 日志，LineGraph 配 Goal(蓝)/Position(黄)/State(粉)/DpadUp(灰)/DpadDown(绿)/Enabled(紫红)，原生截图 1100×650 已存 `.trae/elevator-autonomy-demo/assets/`。
- [x] ascope-02-reverse.jpg：FR-006 途中反向窗口——Down 前 MOVING/速度+2.825/位置 0.490 的反向段特写，约 2445021–2445024.9 绝对秒，GPT 已截取。
- [x] ascope-03-longpress-seq.jpg：FR-005 长按单次触发——短按 0.138 s vs 长按 2.66 s 的 RequestSequence 序列对比，约 2445009–2445018.2，GPT 已截取。
- [x] ascope-04-disable-reenable.jpg：FR-007/008 禁用归零与重使能——3 个 disable 窗口 Volts 归零 + 位置下落 + reenable IDLE/Goal=当前位置，约 2445022–2445038.7，GPT 已截取。
- [x] capture-notes.md：记录四张真实截图的 App、source log、字段/色彩/单位、绝对时间窗口、光标所选值、输出与输入边界说明、截图真实来源。已写入 `.trae/elevator-autonomy-demo/assets/capture-notes.md`。
- [x] 报告 Markdown 嵌入截图引用——四张 AS 截图作正文主图（§3），原科学 SVG 降为补充数据（§6 链接），分工与 GUI 表述已修正，由 GLM 更新报告 MD 并重跑 gen_html_final.py 生成自包含 HTML。
