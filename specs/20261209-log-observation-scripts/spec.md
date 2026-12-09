# 日志查询与回放对比脚本 Lite Spec

日期：2026-12-09；Revision：r1；状态：complete。
用户确认：r1 已确认（2026-12-09，「好的，按这个方案开始实现」）；提交并本地合入 `main` 已确认（2026-12-09，「提交并本地合入 main，然后清理 worktree」）；关联 spec：无。

> **方案结论**：新增 `scripts/wpilog_query.py`，用现有的 RobotPy SDK 读取 `.wpilog`，提供字段查询、时序导出、统计、条件区间、调度事件和回放对比六类查询。脚本不引入新依赖，不改机器人代码和日志格式。

## 1. 需求与边界

排查机器人行为时，每次都要重写同样的三段代码：读日志、把多个字段按时间合成一张表、展开调度事件。电梯验收任务里的 `coordinator_audit.py` 和 `extract_wpilog.py` 各写了一遍，留在任务目录里，别的任务用不上。

本方案把这三段代码收成一个脚本，排查时用一条命令取数：

- **自动失败**：`Auto/Result` 何时变化，前后调度了哪些命令。
- **轮组跟不上**：目标转速和实测转速随时间的变化。
- **视觉拒绝**：每台相机的决定各持续了多久。
- **改完代码回放**：哪些输出变了，从哪一刻开始变。

**不做的事**：

- 实时 NetworkTables 采集，需要时另起任务。
- MCP 服务，以及 pandas、parquet 等新依赖。
- 诊断结论：脚本只给测量值，原因由读代码的人或 agent 判断。
- 机器人代码、日志字段、回放格式的改动。

需求来自对 Chief Delphi 2026 年 AI 调试讨论的调研，各队的做法见 2.2 节。

## 2. 现状与方案

### 2.1 现状

`scripts/` 目前只有生成底盘常量的 `generate_swerve.py`，读日志靠临时代码。依赖清单在 `scripts/requirements-agent.txt`，官方解码方式见 [工作区搭建 §5.2](../../docs/guidance/workspace-setup.md)。

用 `logs/akit_26-12-08_14-24-58.wpilog` 和它的回放日志核对出四个影响脚本设计的事实：

| 事实 | 日志中的数据 | 对脚本的要求 |
| --- | --- | --- |
| 字段多，多数只在变化时记录 | 共 469 个字段；`/DriverStation/Enabled` 只有 4 个样本 | 每个样本的值保持到下一个样本出现 |
| 时间戳单位是纳秒，起点不是 0 | 第一个样本在 2775533.747634 s | 输出用秒，与 AdvantageScope 显示的时间一致 |
| 自定义 struct 的布局记录在日志里 | `/.schema/struct:FrameObservation`，109 字节 | 解码前核对布局 |
| 回放日志保存改代码前后的两份输出 | `/RealOutputs/` 119 项，`/ReplayOutputs/` 108 项 | 按字段名和时间戳配对比较 |

「每个样本的值保持到下一个样本出现」需要举例说明。机器人每一刻都处于使能或未使能状态，而 `/DriverStation/Enabled` 只在状态变化时记录。脚本因此把 2775587.951433 s 的 `true` 视为一直有效，直到 2775592.431484 s 变成 `false`。

有了这条规则，只在变化时记录的字段才能和每周期记录的字段放进同一张表。

### 2.2 调研

| 项目 | 可借鉴的做法 | 采纳结论 |
| --- | --- | --- |
| ClaudeScope（`rylero/TheFRCSuite@df63d24`） | `search-fields`、`range`、`find-threshold`、`stats` 等固定查询动作；时间窗口保留窗口开始前已生效的值 | 采纳查询动作和取值保持规则；不采纳常驻进程 |
| wpilog-mcp（`TripleHelixProgramming/wpilog-mcp@d2be9bb`） | `find_condition` 输出条件成立的起止时刻和时长；`analyze_replay_drift` 按字段名配对两份输出，按时间戳逐样本比较 | 采纳区间输出和回放配对；不采纳 MCP 服务和领域分析工具 |
| wpilib-agent-tools（`edanliahovetsky/wpilib-agent-tools@7f2042a`） | 终端输出有行数上限，并标明是否截断 | 采纳 |
| 254 讲稿（2026 Championship） | 用脚本批量比较实车日志，再用回放验证参数修改 | 只借鉴流程；讲稿没有公开脚本源码 |

本项目与这些工具的差异在数据类型：日志使用 2027 的 `SwerveModuleVelocity`、`ChassisVelocities` 和本工程定义的 `FrameObservation`，通用工具的轮组和视觉分析不认识这些类型。所以脚本按本工程的字段定义解码，不直接接入通用工具。

### 2.3 方案

**一个脚本，六类查询。** 回放比较和查询共用读取、解码代码。仓库约定脚本用 `python -I` 运行，这种模式不能导入同目录的其他文件，因此不拆成两个脚本。

| 子命令 | 回答的问题 | 输出 |
| --- | --- | --- |
| `fields` | 有哪些字段 | 名称、类型、样本数，以及日志的起止时间；可按关键字筛选 |
| `values` | 这些字段随时间怎么变 | 按时间合并的表；struct 和数组展开成多列 |
| `stats` | 这个字段整体怎么样 | 数值列给出样本数、最小、最大、均值、中位数、p95；状态列给出各取值的次数和时长，时长算到下一个样本，最后一个样本算到日志结束 |
| `where` | 什么时刻满足条件 | 每个区间的起止时刻和时长，以及合计时长 |
| `events` | 调度器做了什么 | 每个调度事件一行：时刻、类型、命令、中断者、占用的子系统 |
| `replay-compare` | 改代码后哪些输出变了 | 每对输出的差异样本数、最大差值、首个分歧时刻 |

**struct 和数组怎么显示。** struct 按成员展开，数组按下标展开，每个成员或元素占一列，角度按日志记录的弧度输出。

例如 `/RealOutputs/Localization/FusedPose` 显示为 `translation.x`、`translation.y`、`rotation.value` 三列；`/Drive/State/DriveVolts` 显示为 `DriveVolts[0]` 到 `DriveVolts[3]` 四列。

**自定义 struct 的解码。** `FrameObservation` 和 `FusionParameters` 是本工程定义的类型，RobotPy 没有对应的 Python 类。脚本为这两个类型各写一份字段定义，交给官方 `wpistruct` 解码。

解码前，脚本用日志记录的布局核对这份字段定义。两份布局不同时，脚本停止并打印两份布局。

**输出方式。** 终端最多显示 20 行，超出时标明已截断；加 `--out 文件.csv` 导出完整数据。时间窗口用 `--start`、`--end` 指定，单位是秒，与 AdvantageScope 的时间一致。

**回放比较的规则。**

- 按字段名配对：`/RealOutputs/X` 与 `/ReplayOutputs/X` 比较。
- 按时间戳配对样本：时间戳相同的两个样本算一对。
- 数值差超过 1e-9 记为分歧；其他类型不相等记为分歧。
- `Logger/` 和 `LoggedOpModeRobot/` 下的字段记录各自这一次运行的耗时，不参与比较。
- 只出现在源输出中的字段（如 `Simulation/GroundTruth`）列为「未比较」。

**使用示例**（在仓库根目录运行，`$AGENT_VENV` 指装有数据读取 SDK 的 Python 3.12 环境）：

```sh
# 找出自动相关的字段
$AGENT_VENV/bin/python -I scripts/wpilog_query.py fields logs/akit_26-12-02_00-49-41.wpilog --match Auto

# 列出机器人使能的时间段
$AGENT_VENV/bin/python -I scripts/wpilog_query.py where logs/akit_26-12-08_14-24-58.wpilog \
  --cond "/DriverStation/Enabled == true"

# 比较改代码前后两次运行的输出
$AGENT_VENV/bin/python -I scripts/wpilog_query.py replay-compare logs/akit_26-12-08_14-24-58_replayed.wpilog
```

本方案只新增一个脚本并更新两处文档入口，不影响公共接口、日志回放和模式/设备边界。

| ID | 要改变的行为 | 可判定的验收标准 |
| --- | --- | --- |
| FR-001 | `fields` 列出字段名、类型、样本数和日志起止时间，可按关键字筛选 | 对 `logs/akit_26-12-08_14-24-58.wpilog` 筛选 `FusedPose`，只得到 `/RealOutputs/Localization/FusedPose`，类型 `struct:Pose2d`，3834 个样本 |
| FR-002 | `values` 把一个或多个字段按时间合成一张表；窗口开始前已生效的值保留；struct 和数组展开成列 | `--field /RealOutputs/Drive/Request` 输出 4 行，依次为 Idle、Velocity、Idle、Velocity；`/Vision/Frames/Frames` 首个样本有 3 帧，第 1 帧 `tagCount` 为 5、`solve` 为 MULTITAG |
| FR-003 | `stats` 对数值列给出分布，对状态列给出各取值的次数和时长 | `/RealOutputs/Drive/Request` 的 Idle 出现 2 次、合计 57.768045 s；Velocity 出现 2 次、合计 23.690133 s |
| FR-004 | `where` 支持一个或多个条件（全部成立），输出区间和合计时长 | `/DriverStation/Enabled == true` 得到 2 个区间，合计 23.709826 s；再追加 `/RealOutputs/Drive/Request == Velocity` 后仍是 2 个区间，起点变为 2775587.961449 s 和 2775597.99112 s |
| FR-005 | `events` 把 `/RealOutputs/Scheduler/Events` 中的每个事件展开成一行 | 输出包含 2775587.951433 s 的 INITIALIZE `TeleopDrive`（占用 Drive）和 2775592.431484 s 的 INTERRUPT `TeleopDrive`（中断者 cancel/mode-change） |
| FR-006 | `replay-compare` 按字段名和时间戳配对比较两份输出 | 对 `logs/akit_26-12-08_14-24-58_replayed.wpilog`：91 对输出中 83 对一致，8 对有差异并给出首个分歧时刻；`Localization/FusedPose` 全部一致；11 项列为未比较 |
| FR-007 | `frc-observe` Skill 和工作区搭建 §5.2 写明脚本的运行命令和用途 | 两处文档都能查到 `wpilog_query.py`；脚本通过 Ruff 检查 |

## 3. 实施与验证

按 [任务清单](tasks.md) 实施，按 [测试计划](test-plan.md) 验证。实施顺序是读取与解码、六类查询、文档入口，最后验证并回填结果。

验证在本机 macOS 进行，使用装有 `scripts/requirements-agent.txt` 四个包的 Python 3.12 环境；测试日志取自被 Git 忽略的 `logs/` 目录。

## 4. 修订记录

| Revision | 改变了什么 | 更新了哪些文档 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版 | spec、tasks、test-plan | 待 review |

2026-12-09 用户确认 r1（「好的，按这个方案开始实现」）。实施中做了三处不改变目标的修正，未提升 revision：

- 使用示例里的日志换成 `akit_26-12-02_00-49-41.wpilog`：原示例日志没有自动输出。
- RobotPy 把 `Pose2d.translation` 这类成员提供为方法，脚本按「成员是方法就调用」取值；`Rotation2d.value` 和 `Rotation3d.q` 的成员名与 schema 不同，脚本里用一张表列出对应的取值方法。
- 根 `AGENTS.md` 的 `scripts/` 目录说明补上这个脚本。

2026-12-09 用户确认提交并本地合入 `main`（「提交并本地合入 main，然后清理 worktree」），状态改为 complete；实车日志、Windows 和 Linux 仍未验证。

## 5. 最终结果

分支 `feature/log-observation-scripts`，基线 `638fa89`；已提交并本地合入 `main`，未推送。

- 新增 `scripts/wpilog_query.py`，六类查询按第 2.3 节实现。字段路径可以指向 struct 或数组的成员；回放比较跳过 `Logger/` 和 `LoggedOpModeRobot/` 下的字段，分歧列最多显示 6 个。
- `frc-observe` Skill 的本地数据步骤和实车回放步骤改为先用脚本；工作区搭建 §5.2 增加子命令表和示例。
- 验证：macOS 上按 [测试计划](test-plan.md) 执行，12 项全部符合预期；Ruff 检查通过。
- 未验证：实车日志、Windows 和 Linux。
