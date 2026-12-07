# 验收报告

日期：2026-12-07；Revision：r1；基线：main `3a6aca5`（本机验证时基线为 `1baadee`，当前等价提交 `3a6aca5`，源码树无差异）。
分支：`feature/game-piece-visualizer`。

## 1. 结论

GamePieceVisualizer r1 完成实现与本机验证，交用户验收：

- `./gradlew build` 成功，全库 91 tests / 0 failures / 0 errors / 0 skips；其中 GamePieceVisualizerTest 9/9（8 单元测试 + 1 跨子进程 fixture）。
- 源日志与回放日志经官方 `DataLogReader` 逐条比对完全一致，RobotPy SDK 2027a8 交叉校验 `equal=true`（`.trae/game-piece-visualizer/as-evidence/sdk-check.json`）。
- AdvantageScope 27.0.0-alpha-6 真实截图已取得（持有、三 Fuel、清空），保存到 `.trae/game-piece-visualizer/report-assets/`（本机截图，Git ignored）；归档日志与 SDK 校验在 `.trae/game-piece-visualizer/as-evidence/`（本机归档，Git ignored）。

当前基线无真实 intake source，RobotContainer 两构造器均装配空 source 列表。受控 fixture 含阶段性出现/持有/释放，不是整机 SIM、完整 Robot 回放、真实 IntakeIOSim 或禁用/停转的控制验收，这部分明确作为未来 adapter 验证范围。

## 2. 交付物

| 文件 | 说明 |
| --- | --- |
| `src/main/java/frc/robot/visualization/GamePieceVisualizer.java` | 新建单文件，内嵌 `Source` record；`update()` 发布 `GamePieces/<key>` field-relative `Pose3d[]`；`computeFieldPieces()` 包内可见供测试观察 |
| `src/main/java/frc/robot/RobotContainer.java` | 添加 `GamePieceVisualizer` 字段；两个构造器创建空 source 列表 + `drive::getPose`；`afterScheduler()` 末端调用 |
| `src/test/java/frc/robot/visualization/GamePieceVisualizerTest.java` | 8 个单元测试 + 1 个 fixture 测试（SIM 记录 + REPLAY 恢复，均跨子进程） |
| `src/test/java/frc/robot/visualization/GamePieceVisualizerFixture.java` | record/replay 共用 main 入口，mode 参数区分；300 有效周期、20ms 节拍 |
| `docs/reference/logging.md` | 添加 `GamePieces/<key>` 日志路径行 |
| `docs/reference/coordinates-config.md` | 添加「道具可视化坐标」节 |
| `dashboards/advantagescope/README.md` | 添加「道具可视化（GamePieces 字段）」节 |
| `docs/reference/module-template.md` | 添加 GamePieceVisualizer 条件导航段 |
| `AGENTS.md` | 任务导航表添加「道具可视化 / SimIO 道具」行，指向坐标配置与模块模板 |
| `ARCHITECTURE.md` | 线程与所有权节添加 `GamePieceVisualizer` 段；主循环表添加 `GamePieces/<key>` |

## 3. 最终行为

- `GamePieceVisualizer` 是纯输出层，在 `afterScheduler` 末端 `RobotVisualizer.update()` 之后调用。
- 变换公式：`fieldPiece = fieldRobot × robotAnchor × localPiece`，`fieldRobot = new Pose3d(drive.getPose())`，robot→field 只乘一次。
- 同 key 多来源直接拼接不去重；多 key 分开到 `GamePieces/<key>` 各路径。
- 无 source 时 `update()` 立即返回，无任何输出。
- 已注册 key 即使 `localPieces` 全空也逐周期发空数组清残影（`computeIfAbsent` 保证 key 在结果中）。
- RobotContainer 两个构造器均创建空 source 列表，电梯不伪造道具。
- REPLAY 同路径从恢复输入重算，不运行 Sim IO。

## 4. 测试

### 4.1 单元测试（FR-1~4）

| 测试 | 验证内容 | 状态 |
| --- | --- | --- |
| `translationAtOrigin` | 挂点+机器人变换：pose(0,0,0°)+anchor(0.3,0,0.5)+piece(0.1,0,0)→(0.4,0,0.5) | 通过 |
| `robotYawAppliedOnce` | yaw90 只乘一次：(2,1,90°)→(2,1.4,0.5) yaw90° | 通过 |
| `mechanismPitchAndPieceRotation` | anchor pitch45 + localPiece yaw90：位置 (0.3+0.1cos45,0,1.0−0.1sin45)；worldX→(0,1,0)、worldY→(−cos45,0,sin45) | 通过 |
| `emptyArrayClearsResidual` | 已注册 key 空数组→key 在结果中，size=0 | 通过 |
| `sameKeyTwoSourcesConcatenate` | 同 key 两来源→2 件 | 通过 |
| `multipleKeysSeparate` | coral+algae 两 key→各 1 件 | 通过 |
| `appearHoldRelease` | localPieces []→[piece]→[] | 通过 |
| `noSourceProducesNoOutput` | 空 source 列表→空 Map | 通过 |

### 4.2 fixture 测试（FR-7）

| 测试 | 验证内容 | 状态 |
| --- | --- | --- |
| `simReplayConsistency` | record 子进程记录 300 周期 + replay 子进程恢复 300 周期→GamePieces 各组逐条一致 | 通过 |

fixture 工件路径（Git ignored）：`.trae/game-piece-visualizer/sim.wpilog`、`replay.wpilog`、`sim_stdout.txt`、`sim_stderr.txt`、`replay_stdout.txt`、`replay_stderr.txt`。

- SIM 记录与 REPLAY 恢复都在独立子 JVM 运行，JUnit 自己不启动 Logger。
- record 末尾额外写一尾帧并 `Logger.end()` 落盘，replay 恢复 300 周期再 `Logger.end()`。
- 一致性验证：JUnit 用官方 `org.wpilib.datalog.DataLogReader` 读两份日志，按 GamePieces 各组实际变化逐条比对时间戳与 raw 字节；3 组（coral/algae/fuel）各 4 条完全相等。
- 子 JVM 回放用 Akit `WPILOGReader` 恢复输入，读取时自动跳过 ReplayOutputs。
- RobotPy SDK 2027a8 读日志交叉校验，`.trae/game-piece-visualizer/as-evidence/sdk-check.json` `equal=true`，Coral/Algae/Fuel 各 4 条时间戳与 raw 位姿相同。

### 4.3 代码审查（FR-5, 6）

| 审查项 | 结果 |
| --- | --- |
| `GamePieceVisualizer` 仅 `List<Source>` + `Supplier<Pose2d>`，无 IO/电机/Subsystem 引用 | 通过 |
| RobotContainer source 列表为 `List.of()`，不含电梯 source | 通过 |

### 4.4 构建统计与可复跑步骤

`./gradlew spotlessApply` + `./gradlew build` 成功，完整日志 `.trae/game-piece-visualizer/final-build.log`。从 `build/test-results/test/TEST-*.xml` 实际合计：19 个测试套件、91 tests / 0 skipped / 0 failures / 0 errors。GamePieceVisualizerTest 9/9。

```sh
# 1. 编译 + 全部测试 + 格式检查
./gradlew build

# 2. 仅运行 GamePieceVisualizer 测试
./gradlew test --tests 'frc.robot.visualization.GamePieceVisualizerTest'
```

AS 可视化复现场景步骤（对应下文第 5 节截图）：

| 步骤 | 操作 |
| --- | --- |
| 1 生成日志 | 运行 `./gradlew test --tests 'frc.robot.visualization.GamePieceVisualizerTest'`，fixture 在子 JVM 生成 `sim.wpilog` 与 `replay.wpilog`（`.trae/game-piece-visualizer/`，Git ignored） |
| 2 打开日志 | AdvantageScope 27.0.0-alpha-6 打开 `sim.wpilog`（源日志，前缀 `/RealOutputs`）或 `replay.wpilog`（回放日志，前缀 `/ReplayOutputs`） |
| 3 选 field | 3D Field 选 2025 Field (Welded) 看 Coral/Algae，或 2026 Field 看 Fuel |
| 4 绑机器人 | `Use Custom Assets Folder` 选 `dashboards/advantagescope/assets`；3D Field 把对应前缀的 `Fixture/RobotPose` 设为 Robot 并选择 `1778-2025-demo` 模型；把同前缀 `Robot/Components` 拖到这个 Robot 下设为 Component（数组一次绑定5个组件） |
| 5 绑道具字段 | 在 Poses 区域拖入对应前缀的 `GamePieces/<key>` 字段（源日志 `/RealOutputs/GamePieces/<key>`、回放日志 `/ReplayOutputs/GamePieces/<key>`、完整 NT 增加 `/AdvantageKit` 前缀） |
| 6 选变体 | 先点该字段左侧的 Edit field configuration 按钮，类型选 Game Piece；然后再次点同一个按钮，在菜单顶部选 Coral/Algae/Fuel 变体名称，选择即生效。key 不自动匹配模型 |
| 7 时间轴核对 | 拖时间轴到持有/三 Fuel/清空时刻，核对道具显示与截图一致 |

## 5. AS 可视化验证（FR-8）

使用官方 AdvantageScope 27.0.0-alpha-6，2025 Field (Welded) + Coral/Algae、2026 Field + Fuel，已有 1778 展示模型。

- 配置方式：3D Field 选 field，在 Poses 区域拖入 `GamePieces/<key>` 字段，先点该字段左侧的 Edit field configuration 按钮，类型选 Game Piece；然后再次点同一个按钮，在菜单顶部选 Coral/Algae/Fuel 变体名称，选择即生效。key 不自动匹配模型。
- 源/回放字段分别为 `/RealOutputs/GamePieces/<key>`、`/ReplayOutputs/GamePieces/<key>`；完整 NT 增加 `/AdvantageKit` 前缀。

截图对应归档日志 `.trae/game-piece-visualizer/as-evidence/sim.wpilog`、`replay.wpilog`（本机归档，Git ignored）；SDK 校验 `.trae/game-piece-visualizer/as-evidence/sdk-check.json` `equal=true`。截图在 `.trae/game-piece-visualizer/report-assets/`（真实 AS 截图，本机截图，Git ignored）。复跑步骤可生成新的本机日志，不声称其他 checkout 会附带截图。

### 5.1 持有：2025 field 同时持有 Coral + Algae

+约 2.9s，robot(3,2,45°)，白色管状 Coral 在机构中上部，绿色 Algae 在侧边；底部 Poses 预览与源/回放前缀可见。

![源日志 2025 持有](../../.trae/game-piece-visualizer/report-assets/source-2025-held.jpg)

![回放日志 2025 持有](../../.trae/game-piece-visualizer/report-assets/replay-2025-held.jpg)

### 5.2 三 Fuel：2026 field 三件清晰分开

+约 5.3s，三个黄色 Fuel 清晰分开，Poses 显示 3 values。

![源日志 2026 三 Fuel](../../.trae/game-piece-visualizer/report-assets/source-2026-three-fuel.jpg)

![回放日志 2026 三 Fuel](../../.trae/game-piece-visualizer/report-assets/replay-2026-three-fuel.jpg)

### 5.3 清空：2026 field 无道具

+约 6.7s，Fuel 显示 No values 且无道具。

![源日志 2026 清空](../../.trae/game-piece-visualizer/report-assets/source-2026-cleared.jpg)

![回放日志 2026 清空](../../.trae/game-piece-visualizer/report-assets/replay-2026-cleared.png)

## 6. 未验证项与修订

- 整机 `AKIT_LOG_PATH=... ./gradlew run` 回放：未来真实 adapter 装配后的整机回放入口，当前 v1 不拿它证明 fixture 输出。
- 真实 IntakeIOSim adapter：1778 分支合入后在基线上添加，不在本次 v1 范围。
- 禁用/停转控制验收：受控 fixture 含阶段性出现/持有/释放，但不是真实 IntakeIOSim 或禁用/停转的控制验收，属未来 adapter 验证范围。
- 释放弹道动画与飞行帧：v1 释放 = 消失，不验证。

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版 | spec、plan、research、tasks、test-plan、report | 用户确认 r1，原话"rebase 最新的 main 分支，然后在 worktree 开始实现"；基线 main `3a6aca5`（本机验证时 `1baadee`，等价提交，源码树无差异） |

目标、范围、行为、验收或关键方案变化时，先更新并 review 修订版。本报告为 r1 实现与本机验证交付，交用户验收，不另增 revision。
