# 实施任务

- [x] FR-1~4：新建 `src/main/java/frc/robot/visualization/GamePieceVisualizer.java`（内嵌 `Source` record：`key` + `robotRelativeAnchor` + `localPieces`；`update` 按 key 分组、`fieldRobot × robotAnchor × localPiece` 变换、发布 `GamePieces/<key>`；包内 `computeFieldPieces` 供测试观察真实 production 输出）。
- [x] 全部：在 `RobotContainer.java` 添加 `GamePieceVisualizer` 字段；构造器创建空 source 列表并注入 `drive::getPose`（返回 `localization.current().pose()`，已核实）；`afterScheduler()` 末端在 `visualizer.update()` 之后调用 `gamePieceVisualizer.update()`；两个构造器同步处理。
- [x] FR-1~4：编写单元测试 `GamePieceVisualizerTest`（mock source + mock pose，覆盖挂点+机器人变换/yaw90/机构旋转/出现/保持/移除/同类多件多来源/多类型/空语义）。
- [x] FR-7：编写受控 fixture（标准 JUnit + 官方 Logger/WPILOGWriter/WPILOGReader + processInputs；在 SIM 记录和 REPLAY 恢复两种阶段均装配同一组 Source 和输入键，调用同一个生产 GamePieceVisualizer，验证原始快照恢复与输出相同；生成 `.wpilog` 供 AS 查看）。测试执行入口 `./gradlew test --tests 'frc.robot.visualization.GamePieceVisualizerTest'`（含 fixture 场景）+ `./gradlew build`。属示意样例非实机/真实 Intake 集成；不依赖主 Robot 空 source 的 `./gradlew run` 实时 run，不新增生产 debug source/开关/假 intake。SIM 记录与 REPLAY 恢复都在独立子 JVM 运行（同一 `GamePieceVisualizerFixture` main 入口，mode 参数区分），JUnit 自身不启动 Logger，不新增 Gradle 依赖/任务。
- [x] FR-5, 6：代码审查确认 visualizer 不持有 IO/电机/Subsystem 引用、电梯无 source（RobotContainer 空列表）。
- [x] FR-8：实施时直接打开该 fixture 实际生成的源/重算 `.wpilog`，在 AS Poses 区域拖入 `GamePieces/<key>` 字段，点字段左侧 Edit field configuration 按钮，类型选 Game Piece，再在同一菜单顶部选 Variant 名称（2025 field 选 Coral/Algae、2026 field 选 Fuel），保存真实 AS 截图到 `.trae/game-piece-visualizer/report-assets/`（本机截图，Git ignored），对应归档日志 `.trae/game-piece-visualizer/as-evidence/`。不依赖主 Robot 空 source 的实时 run。
- [x] 全部：更新 `docs/reference/logging.md` 添加 `GamePieces/<key>` 日志路径说明。
- [x] 全部：更新 `docs/reference/coordinates-config.md` 添加道具坐标约定（挂点局部帧 → 机器人帧 → 场地帧，只乘一次）。
- [x] 全部：更新 `dashboards/advantagescope/README.md` 添加 GamePieces 字段配置说明（在 Poses 区域拖入字段，点字段左侧 Edit field configuration 按钮，类型选 Game Piece，再在同一菜单顶部选 Variant 名称）。
- [x] 全部：在 `AGENTS.md` 任务导航和 `docs/reference/module-template.md` 添加条件导航，使未来 SimIO 开发能命中通用文件/约定。
- [x] 完成 test-plan 的验证，逐项记录实际结果（`./gradlew build` 通过，91 tests/0 failures/0 errors/0 skips；GamePieceVisualizerTest 9/9；AS 截图已保存）。
- [x] 核对最终 diff，完成 report，交用户 review。