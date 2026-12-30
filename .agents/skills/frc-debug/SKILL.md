---
name: frc-debug
description: 排查 FRC 机器人行为异常，复现仿真或回放问题，定位驾驶、定位、视觉、灯效和机构故障，修复后用原场景复测。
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

## 定位与修复

先保存原判据、失败读数和时段，按[本次需求](../../../docs/guidance/spec-driven-development.md#验收标准与需求不符时)复核。若衡量方式失真，说明原因和更合适的标准，优先从原证据重新判断。真实功能故障和安全风险继续定位。排查中的试跑和复测共用[原预算](../../../docs/guidance/spec-driven-development.md#验收预算)。

1. **复现**。有可用的失败日志直接读。只有原证据不足时才用 [frc-run](../frc-run/SKILL.md) 补样本，保持输入来源、起点、联盟、种子和步骤一致。在[物理训练场](../../../docs/reference/verification-scenarios.md#物理训练场)还要对齐场地版次、负载、电池及选定档位。
2. **取证**：用 [frc-observe](../frc-observe/SKILL.md) 读相关字段（如 `RobotState/Pose/FusedPose`、`Simulation/GroundTruth`、`Pathfinding/Result`、`Scheduler/Events`、`Vision/<相机>/Decision` 和 `Drive/Vision/<相机>/Decision`），定位最早异常点，区分输入/定位/控制/设备执行错误。
3. **假设**：基于代码与数据提出最小假设，不臆测。
4. **修复**。持久改动按[原流程](../../../docs/guidance/spec-driven-development.md)分类。用 [frc-design-review](../frc-design-review/SKILL.md) 从异常点追到负责的调用，找同类问题，在批准范围内修正。方案有变就更新原 spec，关键变化先请用户确认。
5. **复核设备链路**。按 [Sim IO 约定](../../../docs/guidance/development.md#sim-io-实现与仿真验收)同步变化的端口和模型。纯算法改动沿用现有 Phoenix、相机读端和 MuJoCo 世界。分开比较记录输入、机器人判断和实际运动。
6. **复测**。修复后在剩余时间内只复测受影响的行为。优先用原场景对照关键字段。没有新假设或预算不足时停止试跑，说明首个异常、已排除的原因和缺口。一次重试成功不能排除间歇性故障。

## 输出

- 说明根因、改动、复测字段对比与实车验证缺口。改过代码时用 [frc-design-review](../frc-design-review/SKILL.md) 复核实际改动，按[文档维护规则](../../../docs/AGENTS.md)同步受影响的说明。

## 下一步

- 中间值比对和试参留在会话。若确认真实故障，按[长期回归](../../../docs/guidance/development.md#哪些测试值得提交)决定是否补测试。
- 实车相关异常需实车复测时，明确标注为未实车验证，不写成已通过；实车操作另行授权。
