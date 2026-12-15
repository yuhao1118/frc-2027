---
name: frc-debug
description: 发现异常需要定位或修复时使用。复现、调 run/observe 取证、提出假设、批准范围内最小修复、更新对应 Sim IO 并复测。触发：仿真/回放行为异常、定位发散、自动偏离、到点不收敛、灯效/视觉异常。
---

# frc-debug：定位与修复

## 触发时机

- 仿真或回放行为异常：定位发散、自动偏离、到点不收敛、轮组响应异常、视觉/灯效异常。
- 观测数据与预期不符，需要找到最早异常点。

## 先读

- [开发入门](../../../docs/guidance/development.md)：唯一主流程与 Sim IO 验收要求。
- 对应模块 `AGENTS.md`（底盘/视觉/定位/自动/灯效）：模块边界与约定。
- [AGENTS.md](../../../AGENTS.md)：哪些改动需要 review、分支与操作权限。
- **subsystem 诊断**：先读 [子系统 AGENTS](../../../src/main/java/frc/robot/subsystems/AGENTS.md) 获取共用开发规则。CTRE 设备/信号/请求（TalonFX/FXS/Pigeon/CANcoder、CAN 信号设频/optimize、Follower/MM/FOC/timesync）诊断时，按设备文档规则从当前任务 worktree 根 Read 完整 [CTRE 电机使用手册](../../../docs/guidance/ctre-motor-best-practices.md) 再提假设。

## 输入

- 异常现象：哪个场景、哪个字段、预期 vs 实际、大概时间。

## 动作

1. **复现**：用 [frc-run](../frc-run/SKILL.md) 在 SIM 或 REPLAY 稳定复现异常，固定起点与种子（`-Dfrc.sim.seed`）。
2. **取证**：用 [frc-observe](../frc-observe/SKILL.md) 读相关字段（如 `RobotState/Pose/FusedPose`、`Simulation/GroundTruth`、`Auto/Result`、`Scheduler/Events`、`Vision/<相机>/Decision`），定位最早异常点，区分输入/定位/控制/设备执行错误。
3. **假设**：基于代码与数据提出最小假设，不臆测。
4. **修复**：在已批准范围内做最小修复；超出当前批准目标或范围时先停止、回 AGENTS.md 走 spec 流程（升级 Lite/Full 并等待 review），不在 debug 里擅自扩大范围。持久改动按 AGENTS 分类。
5. **更新对应 Sim IO**：只有 IO 契约或功能变化时才同步对应 Sim IO（见 development.md Sim IO 验收要求）；纯算法改动（控制器增益/前馈、定位融合策略、跟随器逻辑、灯效动画）可复用现有 Sim IO——底盘复用共用 Phoenix 与官方 `SimSwerveDrivetrain`，视觉复用实车读取端，不另建物理或视觉生产端。
6. **复测**：按原场景复测，读同一组字段确认异常消失且无回归；记录复测证据。

## 输出

- 修复结果与复测证据：根因、改动、复测字段对比、是否需进一步实车验收。

## 下一步

- 回原场景复测通过则结束；仍异常则回到第 1 步。
- 实车相关异常需实车复测时，明确标注为未实车验证，不写成已通过；实车操作另行授权。
