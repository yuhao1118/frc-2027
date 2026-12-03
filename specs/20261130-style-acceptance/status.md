# 风格整改阶段记录

> 历史验收。这里的旧工具通过与哈希统计不作为当前成绩，现行编写和工具规则见 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md)。

按用户要求，工作停在风格整改及构建检查完成的节点，后续完整验收尚未启动。

已完成：

- 85 个 Java 文件具备中文职责说明，包含 81 个手写文件和 4 个经模板重生成的文件。
- 正文包全名引用由 124 处降至 0；生产代码三目为 0。
- 47 个不少于 30 物理行的手写方法已检查空行分块及中文注释；整理了反馈误差、模型和相机等变量命名。
- 模型导出改为固定字段结构；两份模型、轨迹资产及 corvus 原始输出与整改前快照逐字节一致，7 份 vendor 定义未变。
- `spotlessApply build exportModels` 成功，45 项普通测试、Checkstyle、新增文件说明/import 检查、Ruff 和资产校验通过。
- 已初始化 Git，当前分支为 `refactor/style-acceptance`；尚无首次提交、实际 `main` 引用或远端，未提交、推送或部署。

[风格检查明细](../../.trae/archive/specs/20261130-style-acceptance/style-evidence.json)在本机归档保存历史校验和与统计。完整构建及检查日志位于当时的 `/tmp/frc-style-acceptance-20261130/`；整改前快照为该目录下的 `baseline.tar`。

恢复工作时，从 `validateSeason` 开始，再运行完整 Robot 仿真/回放、批量日志重算、SystemCore 离线打包检查和验收报告汇总。旧报告中的闭环与回放结论属于此前版本，不能当成本次整改后的复验结果。

Windows/Linux Phoenix 原生烟测、AdvantageScope GUI 导入和实车验收仍待对应环境。严重第三方兼容问题须停止受影响阶段并报告方案，不打补丁绕过。
