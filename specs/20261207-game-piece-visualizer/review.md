# Review 记录

## 第一轮：协调者复核问题 → 修复

| # | 协调者问题 | 修复 |
| --- | --- | --- |
| 1 | 需求未真正覆盖"Sim IO 更新示意道具"，source 简化成 linebreak 检测可视化 | spec §3 加 intake 运行→凭空出现→跟随→释放消失完整流程表；明确道具状态/有无/局部位姿快照由 SimIO 简化逻辑产生，经 @AutoLog inputs/processInputs 记录恢复；beam-break 是可选真实观测来源，示意层不为此改传感器/hasPiece/控制；禁用/停转保留有料快照 |
| 2 | 机构挂点未明确，ArmIOSim 不应读 Elevator/Drive | Source 改为内嵌 record（单文件），含 key + robotRelativeAnchor + localPieces；公式 `fieldRobot × robotAnchor × localPiece`；anchor 由装配层从已记录输入算（复用 RobotVisualizer 几何），不按 GLB 索引耦合；robot→field 只乘一次 |
| 3 | 类型与模型未彻底解耦，误述"type 名自动匹配日志路径" | research §1 明确 AS 无自动匹配能力；spec §3 改为 key 是日志分组标识，用户在 AS 手动选字段并指定模型；删除"类型名与日志路径对应"误述 |
| 4 | drive::getPose 误为 fusedPose()；new Transform3d(piece) 单参数构造未成立 | 全部改为 `drive::getPose`（返回 `localization.current().pose()`，已核实）；代码用 `new Transform3d(trans, rot)` 已知签名；spec 用概念公式，plan 给完整代码标明拟议接口 |
| 5 | AS FRC:Axes gamePieces 未定，泛泛兜底"手工添加模型" | research §1 明确 AS 26.0.0 `FRC:Axes` `gamePieces=[]` 已核实；列出官方 field 自带模型；spec/research 改为沿用官方 field + 已有 1778 机器人模型，不制作跨赛季资产包；删除"手工添加模型"兜底 |
| 6 | v1 范围不清，"无 source→发空数组"错误，电梯可能假装有道具 | spec §3 明确 v1 = 通用层 + RobotContainer 挂接 + 接入约定 + 受控 fixture；main 空 source → 无 key 无输出；已注册 key 全空 → 空数组清残影；不加 debug subsystem/假 intake；电梯不伪造道具；1778 adapter 不在 v1 |
| 7 | 重复询问 field-relative source，扩展为物理仿真需求 | spec §1 明确不做 field-relative source 和飞行帧/动画时钟；v1 释放 = 消失；不扩展为物理仿真 |
| 8 | research 254/1678 事实错误 | research §3 改正：254 是单个 `Pose3d`、field-relative（非 robot-relative 数组），只采纳随 claw 运动原则；research §4 改正：1678 `ShotVisualizer.updateFuel` 输出 `Translation3d[50]` 轨迹，多球由 `FieldSim.logFuels` 输出 `Translation3d[]`，非双方 `Pose3d[]`；2910 缺口保持准确不加猜测 |
| 9 | 四年调研只给道具不给玩法，有 360-408+ 无出处数字 | research §7 改为玩法+道具+核心区别；补逐年手册 URL；删除 360-408+ 场地总数；High Note 仅 Note 外观变体 |
| 10 | 验收堆 12 条重复，测试计划有自建脚本 | FR 合并为 8 条（FR-002/010 合并等）；test-plan 用 `./gradlew build` 和 `AKIT_LOG_PATH` REPLAY（参照 frc-run）；fixture 是标准 JUnit/官方 Logger；标明当前为方案审查不预填通过 |
| 11 | tasks 要求"更新日志文档需用户额外授权" | tasks 删除额外授权；改为批准当前 spec 即涵盖 docs 改动；列出 logging.md/coordinates-config.md/dashboard README/AGENTS 导航同步任务 |

## 第二轮：陌生读者复述与 P1–P22/T1–T8 审查

### 流程表复述

读 spec §3 + plan 数据流表，复述主流程：

1. 机构 SimIO 用简化逻辑产生道具状态/有无/局部位姿，经 `@AutoLog` inputs 记录
2. `Logger.processInputs` 记录/恢复这些输入
3. 装配层提供 Source：anchor supplier 从已记录机构输入算挂点位姿，localPieces supplier 从已记录 SimIO 状态算局部道具
4. `GamePieceVisualizer.update` 读 `drive::getPose`，按 `fieldRobot × robotAnchor × localPiece` 变换，按 key 拼接发布 `Pose3d[]`
5. AS Game Piece Objects 读 `GamePieces/<key>` 显示道具；用户手动选模型
6. REPLAY 不运行 SimIO，Logger 恢复输入后 supplier 产出相同结果

复述通过：能回答谁产生快照、谁算挂点、谁做变换、谁显示、REPLAY 如何一致。

### P1–P22 逐条

| 规则 | 结论 | 依据 |
| --- | --- | --- |
| P1 | 未命中 | spec §1 开头给背景和主张，不堆代码细节 |
| P2 | 未命中 | 正文无代码行号/路径堆砌；代码块在 plan 标明拟议接口 |
| P3 | 未命中 | spec 用文字+表格+流程表交替；plan 用数据流表+代码块+风险表 |
| P4 | 未命中 | 每节主载体明确：§1 文字、§2 bullet、§3 文字+表格、§4 验收表 |
| P5 | 未命中 | bullet 有小标题+解释，未超 3 层 |
| P6 | 未命中 | 无高亮块滥用；spec 无高亮块 |
| P7 | 未命中 | 验收表/流程表有主次结构 |
| P8 | 不适用 | 简洁 spec 场景，表格单元格不需要嵌套组件 |
| P9 | 不适用 | 简洁 spec 场景，读者是 FRC 架构维护者，术语已懂；不强制名词解释表 |
| P10 | 未命中 | 无对比表需求 |
| P11 | 未命中 | plan 数据流表覆盖主流程，角色/动作/结果完整 |
| P12 | 未命中 | spec §3 intake 流程表是完整例子（出现→跟随→消失→禁用保持） |
| P13 | 未命中 | 无长句串多动作 |
| P14 | 曾命中 | 已发现scope长段，末轮拆分；其他扫描信号按简洁spec目的判断，行内接口与表格保留，当前无实施截图 |
| P15 | 不适用 | 无需画板 |
| P16 | 不适用 | 当前为方案审查，无真实截图；FR-8 标明实施后补截图，不 mock |
| P17 | 未命中 | spec 6 个一级章节，最多 2 层 |
| P18 | 未命中 | 无防御性表达；未决项明确列出 |
| P19 | 不适用 | Markdown 草稿阶段，未转飞书 |
| P20 | 已命中并遵守 | 本轮修改重新读 P1–P22/T1–T8 并逐条审查 |
| P21 | 未命中 | 无 emoji/表头底色；简洁 spec 场景不需要视觉编码 |
| P22 | 未命中 | 开头 2-3 行给背景和判断；全文无重复结论 |

### T1–T8 逐条

| 规则 | 结论 | 依据 |
| --- | --- | --- |
| T1 | 未命中 | plan 数据流表是完整步骤表，覆盖主流程每一步 |
| T2 | 未命中 | plan 代码块有完整 imports/类型/变量/调用，标明拟议接口，用已知签名 |
| T3 | 未命中 | 数据流表说明列写谁—做了什么—效果/结果 |
| T4 | 未命中 | 读者读完数据流表能复述主流程（已验证） |
| T5 | 不适用 | 当前无真实截图；FR-8 标明实施后补 |
| T6 | 未命中 | 表格列按读者问题保留；无冗余列 |
| T7 | 不适用 | 简洁 spec 场景，数据流表说明列用纯段落，不需 bullet+高亮+引用组合 |
| T8 | 已命中并遵守 | 两轮复查记录在本文件 |

### 接受项及理由

1. **Source 内嵌 record 而非独立文件**：用户只想一个新增文件，内嵌 record 满足"小而美"。
2. **anchor + localPieces 双 supplier**：SimIO 只需知道局部帧，装配层组合多机构输入算挂点，ArmIOSim 不读 Elevator/Drive。
3. **key 不匹配 AS 模型名**：AS 无自动匹配能力，用户手动配置更可靠。
4. **v1 不加 debug subsystem/假 intake**：用户主张小而美，电梯不伪造道具。
5. **不预填验收通过**：当前为方案审查，未运行 SIM/REPLAY。

## 第三轮：r1 最后三项精确修正

| # | 问题 | 修复 |
| --- | --- | --- |
| 1 | research §4 FieldSim 路径错（误为 `field/FieldSim.java`，实际同 ShotVisualizer 在 `field/rebuilt/FieldSim.java`） | 改正路径为 `src/main/java/frc/lib/sim/field/rebuilt/FieldSim.java`，两处源分别加完整固定 commit GitHub 链接 |
| 2 | v1 RobotContainer 空 source，直接 `AKIT_LOG_PATH=<fixture日志> ./gradlew run` 启动普通 Robot 无 GamePieces 输出，不能验证 fixture；`./gradlew run` SIM 也不会出现道具 | spec/tasks/test-plan/plan FR-7/FR-8 改为：受控 fixture 用官方 Logger/WPILOGWriter/WPILOGReader + processInputs，SIM 记录与 REPLAY 恢复两阶段装配同一组 Source/输入键、调用同一生产 visualizer；测试入口 `./gradlew test --tests 'frc.robot.visualization.GamePieceVisualizerTest'` + `./gradlew build`；AS 验收直接打开 fixture 实际生成的源/重算 `.wpilog` 选 2025/2026 field 看道具；不依赖主 Robot 空 source 实时 run，不加生产 debug source/开关/假 intake；`AKIT_LOG_PATH=... ./gradlew run` 是未来整机回放入口，当前 v1 不拿它证明 fixture 输出；不说成整机 SIM/整机 REPLAY 验收 |
| 3 | research §3 "SimIO 产 robot-relative 局部快照"与局部挂点帧冲突；§2 称官方 static supplier "REPLAY 不安全"不准确 | §3 改为"SimIO 产挂点局部快照，挂点供应者把它带到机器人坐标，visualizer 带到场地坐标"；§2 改为"不采用全局可变 supplier 和独立 Command 计时动画，本项目选择实例注入+输入快照恢复" |

## 第四轮：引用修正与超长段落拆分

| # | 问题 | 修复 |
| --- | --- | --- |
| 1 | research §4 两个 GitHub 链接仓库名虚构（team1678/2026RobotCode） | 核实 git remote 为 frc1678/C2026-Public；两处链接改为该仓库，保留已核实 commit 与文件路径 |
| 2 | spec §3 "v1 范围" 733 字单段，违反 P13/P14 | 拆为短结构：v1 交付一行 + 三条 bullet（记录与恢复/可视化验收/空状态）+ 收尾一行；命令与详细验收只在 test-plan，不在主 spec 重复 |

shape_scan：本轮未自行执行；协调者已运行官方 shape_scan.py，最终会再跑。

## 遗留项

- 真实 1778 intake adapter：待合入基线后适配，不在 v1 范围。
- AS 截图：实施后直接打开 fixture `.wpilog` 补，不 mock。
- 飞行帧/field-relative source：v1 不做，用户主张已收敛。