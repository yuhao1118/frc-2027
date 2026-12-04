# 验收报告

关联：[spec.md](spec.md) · [plan.md](plan.md) · [research.md](research.md) · [tasks.md](tasks.md) · [test-plan.md](test-plan.md)。
Revision：r6；基线：`feature/agent-tooling` @ `4675385`（main 干净，无提交合入）。
填写日期：2026-12-04；执行者：GLM 5.2（文档执笔），父 agent 提供运行证据并复测示例。

## 主结论

范围实现已完成——文档、Skill、场景、共用依赖清单与观测方式均已落地并通过静态核对。完整验收仍有缺口：T09 四场景（straight/arc/禁用停车/取消重运行）未实跑，T10 场景运行同 T09 待测，T12 实车 SFTP 传输未验证。已验证项不拔高为未跑项的通过。

## SDK 时间戳单位差异与正确换算

协调者实际内省 2027 Python SDK（证据 [timestamp-unit-check.log](../../.trae/agent-tooling-evidence/timestamp-unit-check.log)），确认：

- `DataLogRecord.get_timestamp()` 返回 **整数纳秒**（docstring：`Timestamp, in integer nanoseconds`）。
- `ntcore.Subscriber.get_last_change()` 返回 **纳秒**。
- `ntcore._now()` 以 1 ns 递增，与 value/connection 时间戳同一时间基准。

因此 2027 Python API 的日志与 NT 时间戳是纳秒，不是旧示例所写的微秒。文档示例已全部修正为 `ts_ns`、`elapsed = (ts_ns - first_ts) / 1e9` 秒，打印秒或 ns。此次只描述 SDK getter 返回纳秒及秒换算；`.wpilog` 文件格式版本观察到 `0x100`（256），不未经核实断言跨版本磁盘格式未变。

源/回放共享时间戳比对仍用纳秒键：19477 个共享时间戳的 FusedPose 位置/角度 diff 均为 0，时间列键改为 ns 不改变比对结果。父 agent 临时代码与 CSV 列名已同步修复，30–31s 选时段导出已实跑 100 条记录（证据 [log-window-read.log](../../.trae/agent-tooling-evidence/log-window-read.log)）。

## 验证项结果

| ID | 需求 | 结果 | 说明 |
| --- | --- | --- | --- |
| T01 | FR-001/004/005 文档一致性 | 通过（静态） | 职责不重叠；`document-links.log` 核查 138 个范围内本地链接、0 缺失；CLAUDE.md 仍只 `@AGENTS.md`；无重复总流程 |
| T02 | FR-002 工具版本核实 | 通过（静态） | 三层分类；RobotPy 四包 `2027.0.0a8` 与项目 WPILib `2027.0.0-alpha-8` 对应；核实状态按实际标注（见下「工具实测」） |
| T03 | FR-003 初始化流程 | 通过（静态） | workspace-setup 跨平台命令齐备（macOS/Linux/Windows）；不重生成资产 |
| T04 | FR-004 开发主流程 | 通过（静态） | development.md 含基线复现→实施→运行→观测→修复→交付 + Sim IO 验收要求 |
| T05 | FR-005 日志字段映射 | 通过（静态） | NT/源日志/回放路径对应正确；不改原始契约 |
| T06 | FR-006 Skill 完整性 | 通过（静态） | 四份 SKILL.md 各含触发/必读/输入/动作/输出/下一步 |
| T07 | FR-007 Skill 协作 | 通过（静态） | 四 Skill 相互引用无约束冲突；`.trae/` 入 Git 忽略；跨平台规则在 docs |
| T08 | FR-008 观测能力 | 通过（实测） | 见下「T08 观测实测」 |
| T09 | FR-009 Sim IO 仿真验证 | 部分通过 | 静态 SimIO 核对完成；SIM 启动与 NT 读数成功；straight/arc/禁用/取消四场景未跑 |
| T10 | FR-010 标准场景 | 部分通过 | 四场景文档完成；运行同 T09 待测 |
| T11 | FR-011 改动清单核对 | 通过（静态） | 完整 diff 含 untracked 范围已查，均在批准范围内 |
| T12 | FR-012 实车日志获取 | 未验证 | 见下「未完成项与限制」 |
| 全局 | 构建/格式/普通测试 | 通过（实测） | `./gradlew build` 成功，51 tests / 15 suites / 0 failures / 0 errors / 0 skips（[build-baseline.log](../../.trae/agent-tooling-evidence/build-baseline.log)） |

## T08 观测实测

- **SDK 安装**：项目外 CPython 3.12 venv 装四包 `2027.0.0a8`（`sdk-install.log`），`from wpilog import DataLogReader` 可导入。
- **API 可用**：`DataLogReader.is_valid()` / `get_version()` / `get_buffer_identifier()` 实际可用（`sdk-api-check.log`）；`get_atomic`、`RawTopic.subscribe` 签名与文档示例一致。
- **NT 读取**：订阅 `Pose2d` struct 字段成功，document-examples-run 示例 1 获得有效样本（[document-examples-run.log](../../.trae/agent-tooling-evidence/document-examples-run.log)）；NT CSV 列名已用 `timestamp_ns`（`nt-baseline.csv`）。
- **`.wpilog` 读取**：示例 2 读 GroundTruth 成功，`version=0x100`（格式 256）；时间戳单位已修正为纳秒，两段最终示例已复测通过。
- **回放比对**：源 19478 / 回放 19477 条 FusedPose 记录，19477 个共享时间戳位置/角度 diff 均为 0（[replay-comparison.json](../../.trae/agent-tooling-evidence/replay-comparison.json)）；源比回放多 1 条末端记录，不能据此拔高为路径精度通过。
- **三维标签**：3 相机 TagPoses 在共享时间戳相同（`replay-comparison.json`）。
- **选时段读日志**：30–31s 选 100 样本导出 CSV，已实跑 100 条记录（[log-window-read.log](../../.trae/agent-tooling-evidence/log-window-read.log)）。

## 工具实测

- **Choreo CLI**：官方 `2027alpha3` 对项目外完整输入生成 straight（48 samples，2.3341s，exit success，[choreo-cli-generation-complete-input.log](../../.trae/agent-tooling-evidence/choreo-cli-generation-complete-input.log)）；仓库资产未变；本机 app `2026.0.3` 未用于求解。
- **AdvantageScope**：`26.0.0` 打开 448 字段、3m 原日志可播放，游标前进并暂停（[gui-verification.json](../../.trae/agent-tooling-evidence/gui-verification.json)）。

## 未完成项与限制

- **T09/T10 场景运行**：四场景实际运行需 GUI 选路线/使能。官方 SIM 窗口是 `java` 进程，无 bundle ID，Computer Use 无法操作，因此无法自动选路线/使能（`gui-sim-summary.json` 无 Auto/Result 记录）。用户协助请求（选 blue + straight、使能、完成后禁用）未回。DS socket 连接成功不等同自动验收。
- **T12 实车日志传输**：标准客户端 OpenSSH 10.5p1 与 `/usr/bin/sftp` 可用；`localhost:22` errno 61 拒绝（本机无 SSH 服务），无 SystemCore 端点。不自建 SFTP 服务、不接真车，传输未验证。T12 流程文档完整（frc-observe Skill + environment + workspace-setup + logging 字段引用），缺真实端点实测。
- **平台与硬件**：Windows/Linux/手柄/实车本轮无授权或无对应平台，未测。
