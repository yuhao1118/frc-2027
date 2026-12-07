# 测试计划

范围：本次必需的模式（SIM 记录/REPLAY 恢复）、平台（桌面单元测试 + fixture 回放 + AS 打开 `.wpilog`）、场景与边界。不涉及实车，不依赖主 Robot 空 source 的 `./gradlew run` 实时 run。本机验证已完成：`./gradlew build` 通过，91 tests/0 failures/0 errors/0 skips，GamePieceVisualizerTest 9/9；AS 真实截图已保存到 `.trae/game-piece-visualizer/report-assets/`（本机截图，Git ignored）。

## 普通单元测试

命令：`./gradlew build`（编译 + 普通测试 + 格式检查）。

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 |
| --- | --- | --- | --- |
| FR-1 | 挂点 + 机器人变换 | `computeFieldPieces`：anchor `(0.3,0,0.5,identity)` + localPiece `(0.1,0,0,identity)` + pose `(0,0,0°)` | `coral` 含 1 项，位置 = `(0.4,0,0.5)` |
| FR-1 | yaw 90° 只乘一次 | pose `(2,1,90°)` + anchor `(0.3,0,0.5,identity)` + localPiece `(0.1,0,0,identity)` | 位置 = `(2,1.4,0.5)`；yaw = 90° |
| FR-1 | 机构旋转改变 anchor | anchor `(0.3,0,1.0,pitch45)` + localPiece `(0.1,0,0,yaw90)` | 位置 = `(0.3+0.1cos45,0,1.0−0.1sin45)`；worldX→(0,1,0)、worldY→(−cos45,0,sin45) |
| FR-2 | 出现/保持/移除 | localPieces 从 `[]`→`[piece]`→`[]` | 道具出现、跟随、消失 |
| FR-3 | 同类多件多来源 | 两个同 key source 各 1 件 | `coral` 含 2 项 |
| FR-3 | 多类型分离 | source A key=`coral`，source B key=`algae` | 两条路径各含 1 项 |
| FR-4 | 无 source 无输出 | 空 source 列表 | `computeFieldPieces` 返回空 Map |
| FR-4 | 已注册 key 全空 | 已注册 key 但 source 返回 `[]` | 该 key 空列表（清残影） |

## 受控 fixture 回放测试

fixture 性质：标准 JUnit 测试 + 官方 Logger/WPILOGWriter/WPILOGReader + processInputs。在 SIM 记录和 REPLAY 恢复两种阶段均装配同一组 Source 和输入键，调用同一个生产 GamePieceVisualizer，验证原始快照恢复与输出相同；生成 `.wpilog` 供 AS 查看。属示意样例非实机/真实 Intake 集成，不依赖主 Robot 空 source 的 `./gradlew run` 实时 run，不新增生产 debug source/开关/假 intake。不新增自建 verify 脚本或 Gradle 任务。

Logger 是静态单例，不能在同 JVM 重启。SIM 记录与 REPLAY 恢复都在独立子 JVM 运行（同一 `GamePieceVisualizerFixture` main 入口，`record`/`replay` mode 参数区分）；JUnit 自己不启动 Logger，用 `ProcessBuilder` 启动两个子 Java 进程，子进程继承 `java.class.path` 与 `java.library.path`，不新增 Gradle 依赖/任务。fixture 日志路径固定在 `.trae/game-piece-visualizer/`（Git ignored），300 个有效周期、20ms 节拍，实际日志约 7.1s 便于 AS 时间轴；record 末尾额外写一尾帧并 `Logger.end()` 落盘，replay 恢复 300 周期再 `Logger.end()`。

测试执行入口：`./gradlew test --tests 'frc.robot.visualization.GamePieceVisualizerTest'`（含 fixture 场景）以及 `./gradlew build`。

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 |
| --- | --- | --- | --- |
| FR-7 | SIM 记录与 REPLAY 恢复一致 | record 子进程用 WPILOGWriter 记录 300 周期的 `Fixture/PieceInputs` + `GamePieces/<key>`；replay 子进程用 WPILOGReader + processInputs 恢复同一组 Source/输入键，调用同一 production visualizer | JUnit 用官方 `DataLogReader` 读两份日志，按 GamePieces 各组逐条比对时间戳与原始字节；3 组（coral/algae/fuel）各 4 条完全相等；RobotPy SDK 2027a8 读日志交叉校验 `sdk-check.json` `equal=true` |

## 代码审查

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 |
| --- | --- | --- | --- |
| FR-5 | 无控制反馈 | 审查 `GamePieceVisualizer` 字段 | 仅 `List<Source>` + `Supplier<Pose2d>`，无 IO/电机/Subsystem 引用 |
| FR-6 | 电梯不伪造道具 | 审查 `RobotContainer` source 列表装配 | 空列表 `List.of()`，不含电梯相关 source |

## AS 可视化验证

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 |
| --- | --- | --- | --- |
| FR-8 | AS 道具模型显示 | 直接打开 `.trae/game-piece-visualizer/sim.wpilog` 和 `replay.wpilog`；在 AS Poses 区域拖入 `GamePieces/<key>` 字段，点字段左侧 Edit field configuration 按钮，类型选 Game Piece，再在同一菜单顶部选 Variant 名称（Coral/Algae/Fuel）；选 2025 field 看 coral+algae、选 2026 field 看多 fuel | 道具模型在 AS 3D Field 正确显示位置与朝向；真实 AS 截图已保存到 `.trae/game-piece-visualizer/report-assets/`（持有/三 Fuel/清空，本机截图，Git ignored），对应归档日志在 `as-evidence/` |

## 未验证项

- 整机 `AKIT_LOG_PATH=... ./gradlew run` 回放：未来真实 adapter 装配后的整机回放入口，当前 v1 不拿它证明 fixture 输出。
- 真实 IntakeIOSim adapter：1778 分支合入后在基线上添加，不在本次 v1 范围。
- 释放弹道动画与飞行帧：v1 释放 = 消失，不验证。