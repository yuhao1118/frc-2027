---
name: frc-debug
description: 为 FRC 代码、工具、脚本和测试定方案、调整方案或验收实现时，检查架构、目录、命名和可读性。也用于定位和修复仿真、回放、驾驶、定位、视觉或机构异常。仅运行场景或查看日志时用 frc-run 或 frc-observe。
---

# frc-debug：开发、定位与修复

## 触发时机

- 讨论命名、目录和职责，开发或重构，验收这次改动。只给建议时停在方案阶段。
- 仿真或回放行为异常：定位发散、自动偏离、到点不收敛、轮组响应异常、视觉/灯效异常。
- 观测数据与预期不符，需要找到最早异常点。

## 先读

- [开发入门](../../../docs/guidance/development.md)：唯一主流程与 Sim IO 验收要求。
- [软件设计](../../../docs/guidance/software-design.md)与[代码风格](../../../docs/guidance/code-style.md)用于代码改动。
- 对应模块 `AGENTS.md`（底盘/视觉/定位/自动/灯效）：模块边界与约定。
- [AGENTS.md](../../../AGENTS.md)：哪些改动需要 review、分支与操作权限。
- **subsystem 诊断**：先读 [子系统 AGENTS](../../../src/main/java/frc/robot/subsystems/AGENTS.md) 获取共用开发规则。CTRE 设备/信号/请求（TalonFX/FXS/Pigeon/CANcoder、CAN 信号设频/optimize、Follower/MM/FOC/timesync）诊断时，按设备文档规则从当前任务 worktree 根 Read 完整 [CTRE 电机使用手册](../../../docs/guidance/ctre-motor-best-practices.md) 再提假设。

## 输入

- 开发或重构时先确认目标行为、受影响模块和验收依据。
- 排障时记录场景、字段、预期与实际差异及大致时间。

## 开发与修复共用步骤

先在目标工作区读上述主文，按[原流程](../../../docs/guidance/spec-driven-development.md#先找当前任务)确定任务与审批范围。按[设计自查](../../../docs/guidance/software-design.md#设计自查)做当前阶段的检查。排障先按下文定位，确定要改代码后再定修复方案。

1. **定方案**。从队员的问题预测文件位置，读同级先例和实际调用。按[任务深度](../../../docs/guidance/spec-driven-development.md#设计与维护的深度)说明分工，用关键调用试读名字。
2. **调整方案**。只追踪变化影响的调用和数据，检查原来的分工和名字是否仍合适。按[修正与再评审](../../../docs/guidance/spec-driven-development.md#4-修正与再评审)更新原方案。
3. **实施结束验收**。在批准范围内完成实施后，按[验收操作](../../../docs/guidance/acceptance.md)验证行为，同时对照 diff、新文件和调用方回答最初的问题。把具体落点、读起来有歧义的名字及处理写进已有结果。按[文档维护规则](../../../docs/AGENTS.md)同步受影响的说明和入口。

## 出现异常时

1. **复现**：用 [frc-run](../frc-run/SKILL.md) 记录原始证据，沿用同一输入来源、起点、联盟、种子和步骤复现。在[物理训练场](../../../docs/reference/verification-scenarios.md#物理训练场)还要对齐场地版次、负载、电池及选定档位。先排除环境阻塞或证据缺失，行为场景用新日志，重算用原源日志。
2. **取证**：用 [frc-observe](../frc-observe/SKILL.md) 读相关字段（如 `RobotState/Pose/FusedPose`、`Simulation/GroundTruth`、`Auto/Result`、`Scheduler/Events`、`Vision/<相机>/Decision`），定位最早异常点，区分输入/定位/控制/设备执行错误。
3. **假设**：基于代码与数据提出最小假设，不臆测。
4. **修复**：在已批准范围内做最小修复；超出当前批准目标或范围时先停止、回 AGENTS.md 走 spec 流程（升级 Lite/Full 并等待 review），不在 debug 里擅自扩大范围。持久改动按 AGENTS 分类。
5. **复核设备链路**。按 [Sim IO 约定](../../../docs/guidance/development.md#sim-io-实现与仿真验收)同步变化的端口和模型。纯算法改动沿用现有 Phoenix、相机读端和 MuJoCo 世界。分开比较记录输入、机器人判断和实际运动。
6. **复测**：按原场景复测，读同一组字段确认异常消失且无回归；保留每轮结果和第一处异常，不用重试成功覆盖先前失败。

## 输出

- 开发任务说明实际入口、设计取舍、验证结果与文档影响。修复时补根因、改动、复测字段对比与实车验证缺口。

## 下一步

- 异常修复后回原场景复测，仍异常则从复现重新开始。
- 实车相关异常需实车复测时，明确标注为未实车验证，不写成已通过；实车操作另行授权。
