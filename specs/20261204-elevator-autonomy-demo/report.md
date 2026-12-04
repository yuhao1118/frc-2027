# 工程验收记录

日期：2026-12-04；Revision：r3 approved；验收主体：GLM 5.2（实施 + 仿真 + 取证 + 报告），GPT 协调者只读独立复核（多次纠正）。

## 实施摘要

按 r3 批准范围实现电梯子系统，未改变阈值/模型/关键方案。实际控制器只有 kP=70 与 kG=0.37（比例控制 + 重力补偿），不含 I/D，不称完整 PID。

- 新建 `subsystems/elevator/`：ElevatorIO、ElevatorConfig、ElevatorIOSim（官方 `ElevatorSim` gravity=true）、Elevator（状态机 IDLE/MOVING/HOLDING/TIMEOUT + requestSequence + resetPending）、ElevatorAssembly、ElevatorDefault、RequestElevatorGoal。
- `controls/`：DriverIOInputs 加 dpadUp/dpadDown，DriverIOGamepad 读 `getDpadUpButton()`/`getDpadDownButton()`，DriverControls 暴露快照。
- `Robot.java`：configsFor 加 ElevatorConfig，构造 RobotContainer 传配置，disabledInit 经 modeChanged 传电梯 reset。
- `RobotContainer.java`：两构造器装配电梯，beforeScheduler 加 `elevator.readInputs()`（紧跟 controls.update 之后），configureBindings 加 raw dpad onTrue(RequestElevatorGoal)，close 关电梯。
- `RobotContainerTest.java`：注入构造器补 FakeElevatorIO/elevator，现有 7 用例无回归。
- 新增 `FakeElevatorIO` support + `ElevatorStateMachineTest`（5 用例）。

本轮范围内修正（非控制器调参，kP/kG 未改）：首轮 SIM 前补 `commandedVolts` 与 disabled 日志字段；按 GPT 反馈修 `AtGoal` 为位置/速度 AND 有效控制状态（去掉 HOLDING OR）；同期代码风格修正；harness 夹具多轮修正（见下）。

## 构建与普通测试

`./gradlew spotlessApply build`：BUILD SUCCESSFUL，**56 项测试全 PASS**（电梯 5 + RobotContainerTest 7 + 其余现有无回归）。日志 `evidence/console/build-final2.log`。FR-010 超时锁定的通过依据是其中 `movingTimesOutToTimeoutThenRequestUnlocks`（fake clock）JUnit 用例。

## 完整仿真验收（7 轮，不伪造）

harness：`evidence/harness/ElevatorAcceptanceHarness.java` + `elevator-harness.init.gradle`，经标准 `./gradlew --init-script <临时脚本> run` 启动 `RobotBase.startRobot(Robot::new)`，生产底盘/视觉/灯效/电梯全部实例化，输入用同 JVM 官方 `DriverStationSim`/`GamepadSim`，无 GUI、不直调控制器。

| 轮次 | console | wpilog | 结果 | 真实原因 |
| --- | --- | --- | --- | --- |
| 初始 1 | `harness-run-1.log` | 丢失 | FAIL | harness 计数断言错（长按误把释放后重按的新上升沿当重复） |
| 初始 2 | `harness-run-2.log` | 丢失 | FAIL | harness 计数断言错（跨禁用测试禁用前按下产生正确上升沿但断言期望不增） |
| 初始 3 | `harness-run-3.log` | 18-15-34（在） | harness 自报 PASS，GPT 拒收 | GPT 独立读日志发现 FR-006 未真覆盖：Down 时已到点静止，非途中反向 |
| 返修 1 | `harness-run-r3revise.log` | 18-26-52（在） | FAIL | 反向太晚，Down 时位置 0.9948 m 仍未达上目标 1.10 m，夹具额外要求位置 <0.9 m 故断言失败 |
| 返修 2 | `harness-run-r3revise-2.log` | 18-27-24（在） | FAIL | seq 捕获时机错，反向请求 +1 断言读到 seq=5 失败 |
| 返修 3 | `harness-run-r3revise-3.log` | 18-27-59（丢失） | harness 自报 PASS，GPT 拒收 | 反向输入同时 up=true/down=true 约 2.87 s，非真实 Dpad 换向 |
| 最终 | `harness-run-final.log` | 18-36-10（在） | PASS | 同一步先松 Up 再按 Down，Down 前 MOVING/速度+2.825/位置 0.490 未到点 |

**不声称**：首轮代码即正确（首轮 SIM 前已补日志字段，之后有 AtGoal 与夹具修正）；生产代码修正 0 次；完整 PID（只有 kP+kG）。控制增益 kP70/kG0.37 全程未改。初始前两轮与返修第 3 轮 wpilog 已丢失，保留 console，不编造曲线。最终曲线全部以 18-36-10 为权威源。

## 权威 FR 判定（真实日志 18-36-10）

| FR | 判定 | 证据 |
| --- | --- | --- |
| FR-001 | PASS | seq1 Goal=1.10 收敛，HOLDING 3.481894 s |
| FR-002 | PASS | seq3 Goal=0.20 收敛，HOLDING 3.497229 s |
| FR-003 | PASS | 短按 0.138 s 释放时位置 0.346 m，松手后继续到 1.10 |
| FR-004 | PASS | 连续 enabled 窗口位置容差内 + 速度<0.05 m/s 持续≥0.2 s，随后 HOLDING≥1 s（seq1/3/6 = 3.482/3.497/2.201 s） |
| FR-005 | PASS | 短按 0.138 s +1；长按 2.66 s 仍只 +1；8 次 INITIALIZE=8=最终 RequestSequence，全部 requirements=Elevator |
| FR-006 | PASS | Down 前 pos 0.490231 m/vel +2.825091 m/s/MOVING/目标 1.10；Down 后 Goal=0.20、seq→5，速度转负，t≈13.272 s 到 0.20 HOLDING |
| FR-007 | PASS | 3 个 disable 窗口边界首 tick 后 Volts 归零；位置重力下落 1.10→0.93 |
| FR-008 | PASS | reenable State=IDLE/Volts=0/Goal=当前位置 0.930；跨禁用持续按住 seq 保持 7，松开再按才 +1→8 |
| FR-009 | PASS | Position [0.0000, 1.1010] ⊂ [0,1.397]；Volts [-12,12] ⊂ [-12,12] |
| FR-010 | PASS(verification=JUnit) | `movingTimesOutToTimeoutThenRequestUnlocks` fake-clock PASS；SIM 机械卡阻未注入（not_run） |
| FR-011 | PASS(代码+日志) | dpad 经 controls.update 记录、调度只用快照；REPLAY 仅设计支持（AutoLogged 字段可恢复），未实际跑回放 |
| FR-012 | PASS(代码) | ElevatorIOSim 不读估计器；物理积分按 Constants.LOOP_PERIOD_SECONDS 固定周期推进，控制状态机计时取传入 clock |
| FR-013 | PASS | 7 轮如实记录，不伪造丢失轮次曲线；kP70/kG0.37 未改 |
| FR-014 | PASS | MD + 自包含 HTML：4 张 GUI 截图 base64 内嵌、机制 SVG 内嵌、科学曲线保留链接 |

独立审计：`evidence/audit/coordinator-audit-final.json`（GPT 用官方 `DataLogReader` 只读生成）。分析代码本身的误判与 GPT 介入未隐去：旧分析 JSON 的 4.570807 s 稳定段是跨禁用拼接误判，最终证据中 seq6 HOLDING 实为 2.200788 s，4.57 s 错窗不再出现。

## 未验证项（如实标注）

实车（未接硬件，实车代号电梯为空 IO）；机械卡阻 SIM（FR-010 仅 JUnit fake clock，未注入）；Windows/Linux（仅 macOS darwin）；独立 REPLAY 回放（仅设计支持，未实际运行）；提交/推送/合入 main（不做）。

## 截图阶段事实（2026-12-04 追加，不伪造）

用户澄清：报告正文主图需 AdvantageScope 真实 GUI 截图（原 SVG 可作补充数据）。r3 验收目标与控制阈值不变。

- **已完成**：四张原始 GUI 截图 `ascope-01-overview.jpg` / `ascope-02-reverse.jpg` / `ascope-03-longpress-seq.jpg` / `ascope-04-disable-reenable.jpg`（均 1100×650）已存主工作区 `.trae/elevator-autonomy-demo/assets/`，GPT 在 AdvantageScope（窗口 122390）打开最终 18-36-10 wpilog 实际截取，无合成、无 AI 生图。各图字段/单位/配色/绝对时间窗口/光标所选值/输出与输入边界说明见 `assets/capture-notes.md`。
- **报告已更新**：正文 §3 主图改用四张 AS 截图，原四张科学 SVG 降为 §6 补充数据链接；机制 SVG 标注为机制示意（非 AS 截图）。§1 分工与 §2.1 验证流程已修正「无 GUI」类过时表述——区分仿真验收无 GUI（GLM harness 注入）与报告配图有 GUI（GPT 操作 AdvantageScope）。
- **HTML 已重跑**：`gen_html_final.py` 支持 JPG base64 内嵌，已生成最终自包含 HTML：4 张 JPG base64 内嵌、1 张机制 SVG 内嵌、四张科学 SVG 保留链接，无缺失。
- **如实区分**：实际仿真验收（7 轮 harness）无 GUI、无人工操作；当前报告配图阶段有 GUI、由 GPT 实际操作 AdvantageScope。绝不把 GPT 截图说成 GLM 自主完成 GUI。

## 交付物

展示报告 MD+HTML+SVG+CSV 放主工作区 `.trae/elevator-autonomy-demo/`；原始日志/夹具/脚本在 `evidence/`（相对链接）。不合入 main、不推送、不动真车、保持 main `f927585` 干净。

## 截图版复核局部修正（2026-12-04，r3 范围内不升级 revision）

GPT 配图版复核反馈六项局部修正，不改验收目标/代码/阈值/判定 JSON，不重跑历史验证：

1. 机制 SVG 标注由「手绘示意图」改为「机制示意，非 AdvantageScope 截图」（GLM 绘制 SVG）。
2. 验证流程步骤 7 已在前一轮反映 GLM 写文/HTML/科学 SVG + GPT 截 AS 图，本轮确认。
3. FR-014 与本记录由「inline SVG 来自实测数据」同步为「4 张 GUI 截图 base64 内嵌、机制 SVG 内嵌、科学曲线保留链接」；机制图非日志采样曲线，不混称实测数据图。
4. 第三章导语与四张图注由单段长文改为短引语 + 配色/关键变化/结论短条目。
5. CSV 首 timestamp 实际 2445008.904694（原写 2445008.904714 差 20 µs，不影响三位小数验收）；正文不再明写换算基准，仅保留「截图绝对时间，正文相对时间」。
6. 实际内嵌为 4 张 JPG + 1 张机制 SVG，四张科学 SVG 保留链接；生成器「5 SVG」为读取资产数非内嵌数，已更正，不为凑 5 张重新嵌入科学曲线。

HTML 已据此重跑生成器；未运行机器人、未改生产代码、未提交推送。
