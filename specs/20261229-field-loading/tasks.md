# 实施清单

- [x] 核对最新 main、现有场图、选场规则、寻路与直接试车的调用链。完成 [Alpha 8 资源探查、四图走廊对照和基线](research.md)。
- [x] Yuhao 已批准[当前方案](spec.md)，包括合并为单个 NavigationGrid 类、特征格交给资产测试、年度场响应按实际净空启动。
- [x] F1、F4 在现有 FieldStartupTest 固定四场对照、日志版型 ID、原文和独立原点，按[计划](plan.md)原位重写 FieldDefinition，简化启动和回放。
- [x] F2 修改换边安装与 SIM 核对，保留场景准入、机身摆位和独立验收期望。启动只安装当次换边，容器传已选枚举与 NavigationGrid。面键保留练习场限制，三桩在所有场地使用相同的切向和净空。评审调整后复测 72 项、四场三桩与对应的交叉选场回放，均通过。
- [x] F3、F5 将场地地图测试更名为 FieldMapTest，保留原用例和 field 测试包，补齐资产对照。将 FieldGrid 合入 NavigationGrid，改成只读具体类，删除原文件。四场固定零原点。将 RoutePlannerTest 的匿名平移实现换成对同一解析方法的调用，保留轨迹对照。去掉格图身份、生产抽查和专用查询，收窄异常处理。复核坏图时的对位、预览、拒绝寻路和响应停车。
- [x] F6 在 DriveResponseTest 区分 2026 净空、2024 侧线受阻和错图。ResponseOpModes 直接传通用线段查询，保留命令原有保护。同步底盘试验卡与标定说明。
- [x] F5 更新 README、架构、寻路规则和部署说明，走读换场、只换 Goal、查询擦角三条路径。检查少一个生产文件，未改启动器、搜索、建轨、跟随和路线资产。
- [x] 同步到 `e5595dd`，按[测试计划](test-plan.md)复核构建、386 项普通测试、23 个整车场景组合及 58 份交叉选场回放。按[完成标准](../../docs/guidance/spec-driven-development.md#完成标准)复核实际差异、目录和行数。[验收报告](report.md)记录失败、复测、未覆盖项和 6 张 AdvantageScope 截图。通过独立 PR 交 Yuhao 审阅，未合并或部署。
