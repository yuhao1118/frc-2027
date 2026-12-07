# GamePieceVisualizer Full Spec

日期：2026-12-07；Revision：r1；状态：approved（用户确认 r1，已进入实施；本机验证完成）。
基线：main `3a6aca5`（本机验证时基线为 `1baadee`，当前等价提交 `3a6aca5`，源码树无差异）。
用户确认原话："rebase 最新的 main 分支，然后在 worktree 开始实现"（针对 r1）。
关联：新功能；未来 1778 superstructure 合入后在基线上添加真实 IntakeIOSim adapter。

## 1. 背景与目标

用户希望在 `visualization/` 下引入 `GamePieceVisualizer`，让 Sim IO 在仿真机构运动的同时示意性展示对应道具变化，AdvantageScope 可显示道具与机器人动作的大致关系。主张：只做示意——道具凭空出现、跟随机构位姿、释放消失，不追求物理合理性。

Sim IO 负责本机构的道具状态/有无/局部位姿快照（简化逻辑产生，经 `@AutoLog` inputs / `processInputs` 记录恢复），visualizer 是纯输出层负责收集与坐标变换。beam-break 是可选真实观测来源，示意层不为此改传感器/hasPiece/控制。

明确不做：物理/碰撞/计分/场地拾取、稳定 ID 与跨机构追踪、事件总线/ECS/manager、赛季枚举硬编码、模型下载运行依赖、释放弹道动画与飞行帧（v1 释放 = 消失）、field-relative source。

## 2. 现状与调研

- `RobotVisualizer`（main 1e20ebe）：纯输出层，5 项 robot-relative 组件，读 `elevator.positionMeters()`，不读定位；AS base 位姿做父变换。
- `ElevatorIOSim`：官方 `ElevatorSim`，`processInputs` 记录 `positionMeters`；无道具概念，v1 不给它加。
- `Drive.getPose()` 返回 `localization.current().pose()`；注入 `drive::getPose` 做 robot→field 变换。
- 1778 分支（只读参考）：`IntakeIOSim` 有 linebreak/物理模型，8 组件 `RobotVisualizer`；未合入 main，v1 不依赖。
- AS 26.0.0（已核实）：`FRC:Axes` 的 `gamePieces=[]`；官方 field 自带道具模型——2025 Coral/Algae、2026 Fuel、2023 Cone/Cube、2024 Note/High Note。同页多类型用 2025 field，同类多件用 2026 field；不制作跨赛季资产包，FieldAssembly 运行时布局不变。
- 三队调研：254 道具随 claw（field-relative 单 `Pose3d`，非 robot-relative 数组）；1678 多球用 `Translation3d[]`；2910 未找到同类通用动画器。详见 [调研](research.md)。

## 3. 拟议方案

`GamePieceVisualizer` 是纯输出层（非 Subsystem），在 `afterScheduler` 末端 `RobotVisualizer.update()` 之后调用。只读本周期已 `processInputs` 的快照和 `drive::getPose`；REPLAY 同路径从恢复输入重算，不运行 Sim IO。

**Source（内嵌 record，单文件 `visualization/GamePieceVisualizer.java`）**：

- `String key` — 日志分组标识（如 `coral`），发布到 `GamePieces/<key>`；不要求匹配 AS 模型名
- `Supplier<Pose3d> robotRelativeAnchor` — 机构挂点在机器人坐标系下的位姿，由装配层从已记录输入算（复用 RobotVisualizer 几何或适配函数），不要求 SimIO 知道整车挂点
- `Supplier<Pose3d[]> localPieces` — 道具在挂点坐标系下的局部位姿快照，由 SimIO 简化逻辑产生；空数组 = 无道具

**变换公式**（概念）：`fieldPiece = fieldRobot × robotAnchor × localPiece`。`fieldRobot = new Pose3d(drive.getPose())`，robot→field 只乘一次。同一 key 多个 source 的位姿直接拼接，不去重。

**intake 示意流程**：

| 阶段 | SimIO 简化逻辑 | localPieces | 显示 |
| --- | --- | --- | --- |
| intake 运行中 | 未判定捕获 | `[]` | 无道具 |
| 凭空出现 | 判定已捕获 | `[辊筒处位姿]` | 道具出现 |
| 跟随 | 保持持有 | `[辊筒处位姿]` | 随机器人平转和机构运动跟随 |
| 释放 | 判定释放 | `[]` | 道具消失 |
| 禁用/停转 | 不清快照 | 保持上一周期值 | 道具保持 |

道具凭空出现，不模拟从地面拾取。禁用/停转时 SimIO 不清除已持有快照，道具保持显示。

**AS 模型配置**：Java 只发布 field-relative `Pose3d[]` 到 `GamePieces/<key>`。用户在 AS 3D Field 选 field 后，于 Poses 区域拖入 `GamePieces/<key>` 字段，点该字段左侧的 Edit field configuration 按钮，类型选 Game Piece；选好后同一菜单顶部直接列出该 field 可用的 Variant 名称（2025 为 Coral/Algae，2026 为 Fuel），选名称即完成。key 不自动匹配模型——AS 无"type 名→日志路径"官方能力。沿用官方 field + 已有 1778 机器人模型，不制作跨赛季资产包。

**v1 交付**：通用层、RobotContainer 输出挂接、接入约定和受控 fixture。

- **记录与恢复**：fixture 在两个阶段装配同一组 Source 与输入键，调用同一生产 visualizer；用官方 Logger 输入恢复验证一致性。
- **可视化验收**：打开 fixture 生成的源/重算日志。2025 field 看 Coral/Algae，2026 field 看多件 Fuel，已保存真实 AS 截图（`.trae/game-piece-visualizer/report-assets/`，本机截图，Git ignored；对应归档日志 `.trae/game-piece-visualizer/as-evidence/`）。
- **空状态**：main 不注册道具来源时没有该类输出；已注册 key 的来源全部为空时，每周期发空数组清残影。

真实 IntakeIOSim adapter 在 1778 合入后接到实际基线，不在 v1 范围。fixture 属示意样例；不添加生产 debug 开关或假 intake，电梯不伪造道具。

## 4. 需求与验收

| ID | 需求 | 可判定验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-1 | 挂点 + 机器人变换 | `fieldPiece = fieldRobot × robotAnchor × localPiece`；yaw 90° 只乘一次；机构 pitch 改变 anchor 时道具跟随且朝向随 anchor 旋转 | 单元测试 `translationAtOrigin`、`robotYawAppliedOnce`、`mechanismPitchAndPieceRotation`（anchor pitch45 + localPiece yaw90，验证位置与 worldX/worldY 方向） |
| FR-2 | 出现/保持/移除 | localPieces 从 `[]`→有值→`[]`；道具出现、跟随、消失；禁用/停转时 SimIO 不清快照，道具保持 | 单元测试 + fixture 回放 |
| FR-3 | 同类多件多来源/多类型 | 同 key 两 source 各 1 件 → `GamePieces/<key>` 含 2 件；两 key → 两条路径 | 单元测试（Fuel 多件 + Coral/Algae 多类型） |
| FR-4 | 空语义 | 无 source → 无输出；已注册 key 全空 → 该 key 空数组 | 单元测试 |
| FR-5 | 无控制反馈 | visualizer 不持有 IO/电机/Subsystem 引用 | 代码审查 |
| FR-6 | 电梯不伪造道具 | 电梯无 Source 注册 | 代码审查 |
| FR-7 | SIM/REPLAY 一致 | 受控 fixture 在 SIM 记录与 REPLAY 恢复两阶段装配同一组 Source 与输入键，调用同一生产 GamePieceVisualizer；REPLAY 产出相同 `GamePieces/<key>` | `./gradlew test --tests 'frc.robot.visualization.GamePieceVisualizerTest'`（含 fixture 场景）+ `./gradlew build` |
| FR-8 | AS 实际显示 | 道具模型在 AS 3D Field 正确显示位置与朝向 | 直接打开 fixture 实际生成的源/重算 `.wpilog`：2025 field 看 coral+algae、2026 field 看多 fuel；已保存真实 AS 截图（`.trae/game-piece-visualizer/report-assets/`，本机截图，Git ignored） |

## 5. 实施与未决问题

按 [任务清单](tasks.md) 和 [测试计划](test-plan.md) 实施。本机验证已完成：`./gradlew build` 通过，91 tests/0 failures/0 errors/0 skips，GamePieceVisualizerTest 9/9；受控 fixture 源/回放一致，官方 AS 截图已取得。整机 `./gradlew run` 回放与真车仍未运行。

未来 1778 intake adapter 合入实际基线后：Intake Assembly 暴露 `gamePieceSource()` 返回 Source（anchor 从 pivot/roller 几何算，localPieces 从 linebreak 或简化逻辑算），加入 RobotContainer source 列表。核心接口对接未来 IO 契约已讲清，但不改 main 让电梯假装有道具。

## 6. 修订与交付

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版 | spec、plan、research、tasks、test-plan | 用户确认 r1，原话"rebase 最新的 main 分支，然后在 worktree 开始实现"；基线 main `3a6aca5`（本机验证时 `1baadee`，等价提交，源码树无差异） |

目标、范围、行为、验收或关键方案变化时，先更新并 review 修订版。完成后把最终行为和实际验收写入 report。