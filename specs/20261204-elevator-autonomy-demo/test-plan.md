# 测试计划

Revision：r3；approved 2026-12-04（用户原话"批准 r3，交给 GLM 5.2 执行"）。

范围：SIM（2027 alpha-8，JDK 25）、桌面平台。无实车、无 REPLAY 单独验收（REPLAY 仅验证输入可记录）。
验收主体是项目外 feeder harness 跑真实 Robot 循环 + wpilog 取证；普通 JUnit 仅用于状态机与边界小检查。

## 仿真场景（feeder harness 注入按键 + wpilog 判定）

| 需求 | 场景 | 操作/前提 | 预期结果 |
| --- | --- | --- | --- |
| FR-001 | 上行到点 | enable teleop 稳定；短按 DpadUp 一次 | `RequestSequence`+1、`Goal`=1.10、位置收敛到容差内、`Volts` 含 kG、`State`=HOLDING |
| FR-002 | 下行到点 | 在上 setpoint 短按 DpadDown 一次 | `RequestSequence`+1、`Goal`=0.20、位置收敛 |
| FR-003 | 松手继续 | 按下后立即释放 | `DpadUp` 释放后位置仍继续到 goal，不停 |
| FR-004 | 稳定保持 | 到点后持续 1 s | 位置在容差内、速度<0.05 m/s 持续≥0.2 s、`State`=HOLDING |
| FR-005 | 不重复触发（短按） | 短按 DpadUp（<0.2 s） | `RequestSequence` 只 +1；`/RealOutputs/Scheduler/Events`（string[]，每周期完整 JSON 事件流，对象含 command/event/interruptor/requirements）中 `RequestElevatorGoal` INITIALIZE 事件计数=1 |
| FR-005 | 不重复触发（长按） | 长按 DpadUp 2 s | `RequestSequence` 仍只 +1 |
| FR-006 | 途中反向 | 上行途中按 DpadDown | `RequestSequence`+1、`Goal` 立即改下、位置反向 |
| FR-007 | 禁用归零下落 | 到点后 disable | `Volts`=0；位置因 gravity 自然下落 |
| FR-008 | 不自动续旧 | disable（下落）→enable | `Goal`=当前位置、`State`=IDLE、`Volts`=0；不自动回旧 setpoint |
| FR-008 | 跨禁用边沿无伪触发 | disable 前按住 DpadUp 不放，跨 disable→enable 一直按住 | enable 后 `RequestSequence` 不增加（无新上升沿）；松开再按才 +1 |
| FR-009 | 全程物理范围/电压 | 0.20→1.10→0.20 两个 preset 往返 | 位置始终∈[0,1.397]、`Volts` 始终∈[-12,12] |
| FR-011 | 输入读一次 | 代码 + 回放 | dpad 经 `controls.update` 记录，调度只用快照 |
| FR-012 | 真值独立/传 clock | 代码审查 | `ElevatorIOSim` 不读估计器；控制算法时间取传入 clock |
| FR-013 | 不伪造通过 | 首轮如实记录 | 失败→改逻辑→复跑；通过则写 0 次算法修正 |

## harness 启动/停止/复跑约定

- 启动条件：停旧仿真进程→`RobotBase.startRobot(Robot::new)`→setDsAttached→setRobotMode(TELEOPERATED)→从 `getOpModeOptions()` 选 name=`"Teleop"` 的 id→setOpMode(id)→setEnabled(true)→notifyNewData。
- warmup/心跳：等 `RobotState.isTeleopEnabled() && controls.connected()` 稳定（probe 首轮有 0.510727 s 启动 overrun）再注入按键。
- 按键注入后**核实生产日志** `/Driver/DpadUp`、`/Driver/DpadDown` 真实读到按下/释放，并核实 `/RealOutputs/Elevator/RequestSequence` 对应请求事件——不能只看 raw `Gamepad` getter 或退出码（baseline DriverIO 无 dpad，raw getter≠生产绑定验收）。
- **harness 禁止直调 `elevator.requestGoal` 绕手柄**：电梯运动只来自默认命令 + 手柄 `onTrue`；harness 只注入 DS/按键/读证据，不调用电梯控制方法。
- 按键序列：enable 稳定→DpadUp 上升沿→等收敛→DpadDown 上升沿→等收敛→disable→观察下落→stop。
- 代码变更必须停旧进程重启；不放宽阈值、不改 vendor。
- 日志键见 spec §3.6 契约（`/Driver/DpadUp`、`/RealOutputs/Elevator/{Goal,Position,Velocity,Volts,AtGoal,RequestSequence,State}`、`/RealOutputs/Scheduler/Events`）。**计数只看 `Scheduler/Events` 完整事件流（string[]，每周期 JSON，对象含 command/event/interruptor/requirements）；`/Scheduler/Command`、`/Scheduler/Event` 等单项由 `Robot.recordCommand` 每周期可能多次覆盖、只留最后一项，不得用于推断次数。**

## 普通测试（JUnit，仅必要小检查）

| 需求 | 场景 | 预期 |
| --- | --- | --- |
| FR-009 | ElevatorConfig goal 钳制 | 超界 goal 钳到 [0,1.397]（普通组件边界，不计整机 sim） |
| FR-010 | 状态机超时（fake clock） | MOVING 超 timeoutSec 未稳定→`State`=TIMEOUT、`Volts`=0；新 `requestGoal`→MOVING |
| FR-010 | 状态机稳定转移 | MOVING 到点稳定→HOLDING；IDLE→MOVING（请求）；TIMEOUT 锁定 |
| FR-005 | RequestSequence 单次 | 一次 `requestGoal`→`RequestSequence`+1；重复同 goal 仍 +1 |

不铺大量额外测试；不引入长期自建验证框架。

## 明确不在本轮的验证

- **FR-010 sim 级超时**：本轮不注入机械卡阻；TIMEOUT 逻辑由 fake-clock 单元测试覆盖。真实完整 sim 若自然超时，必须如实记录失败并修正，不得调参制造或掩盖。
- **FR-009 超界输入**：两个固定 preset（0.20/1.10）无法产生超界 goal；goal 钳制由普通组件边界测试覆盖，不做整机超界 sim。
- **故障/卡阻模拟**：不建自建卡阻物理框架；故障用例非本轮。
- 实车：本实验不接真实硬件，所有实车项标未验证。
- REPLAY：仅验证 dpad 输入经 Logger 记录可恢复，不做独立回放验收。
- 跨平台：仅在本机（darwin）桌面仿真验证；Windows/Linux 不在本次范围。
- 电梯功能与稳态运行：baseline input probe 只证 SDK/输入路径，**电梯功能与稳态仍待批准后 GLM 跑 harness 验证**，不预填通过。

## 报告取证

- 用项目外 CPython venv `from wpilog import DataLogReader` 导出位置/目标/电压/速度/请求序号 CSV。
- Python 生成独立 SVG/PNG 科学图，HTML inline SVG；mock 参数与仿真测量明确区分。
- 临时脚本/缓存只放 `/tmp/frc-elevator-autonomy.kp1Zov` 或项目外。
