---
name: frc-debug
description: 讨论目录或命名，开发、重构或修复代码、工具、脚本和测试时，按任务深度检查职责归属和可读性。发现异常时定位与修复。复现、调 run/observe 取证、提出假设、批准范围内最小修复、更新对应 Sim IO 并复测。触发：仿真/回放行为异常、定位发散、自动偏离、到点不收敛、灯效/视觉异常。
---

# frc-debug：开发、定位与修复

## 触发时机

- 讨论代码、工具、脚本或测试如何命名、放在哪里、怎样分工。只给建议时也先核对目录，实施后再复核实际改动。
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

1. 先在目标工作区读上述主文。需要 spec 时[先找当前任务](../../../docs/guidance/spec-driven-development.md#先找当前任务)，继续同一交付就更新原目录。新增、移动文件或调整职责时按[目录走读](../../../docs/guidance/software-design.md#先从目录找一次)记录预计位置，再看同级先例和实际调用，按[任务深度](../../../docs/guidance/spec-driven-development.md#设计与维护的深度)选择最小合适结构。修复时先做下面的复现、取证和定位，再决定修改位置。
2. 落实审批规则后实施，按模块要求验证。新增功能按[验收操作](../../../docs/guidance/acceptance.md)选择正常行为和相关边界，只在遇到异常时进入下方流程。
3. 对照实际 diff 和新增文件复核预计路径、状态归属和退出。用下一次改动指出应改和应保持不变的位置，处理命名或分工偏差。按[文档维护规则](../../../docs/AGENTS.md)处理受影响的长期说明和任务入口。

## 出现异常时

1. **复现**：用 [frc-run](../frc-run/SKILL.md) 记录原始证据，沿用同一输入来源、起点、联盟、种子和步骤复现。在[物理训练场](../../../docs/reference/verification-scenarios.md#物理训练场)还要对齐场地版次、负载、电池及选定档位。先排除环境阻塞或证据缺失，行为场景用新日志，重算用原源日志。
2. **取证**：用 [frc-observe](../frc-observe/SKILL.md) 读相关字段（如 `RobotState/Pose/FusedPose`、`Simulation/GroundTruth`、`Auto/Result`、`Scheduler/Events`、`Vision/<相机>/Decision`），定位最早异常点，区分输入/定位/控制/设备执行错误。
3. **假设**：基于代码与数据提出最小假设，不臆测。
4. **修复**：在已批准范围内做最小修复；超出当前批准目标或范围时先停止、回 AGENTS.md 走 spec 流程（升级 Lite/Full 并等待 review），不在 debug 里擅自扩大范围。持久改动按 AGENTS 分类。
5. **更新对应 Sim IO**：只有 IO 契约或功能变化时才同步对应 Sim IO（见 development.md Sim IO 验收要求）；纯算法改动（控制器增益/前馈、定位融合策略、跟随器逻辑、灯效动画）可复用现有 Sim IO——底盘复用共用 Phoenix 与官方 `SimSwerveDrivetrain`，视觉复用实车读取端，不另建物理或视觉生产端。
6. **复测**：按原场景复测，读同一组字段确认异常消失且无回归；保留每轮结果和第一处异常，不用重试成功覆盖先前失败。

## 输出

- 开发任务说明实际入口、设计取舍、验证结果与文档影响。修复时补根因、改动、复测字段对比与实车验证缺口。

## 下一步

- 异常修复后回原场景复测，仍异常则从复现重新开始。
- 实车相关异常需实车复测时，明确标注为未实车验证，不写成已通过；实车操作另行授权。
