# 测试计划

范围：`scripts/wpilog_query.py` 的六类查询，以及 `frc-observe` Skill 和工作区搭建 §5.2 的文档入口。验证只在 macOS 进行，不涉及 Java 代码、仿真运行和实车。

命令在仓库根目录执行。`$AGENT_VENV` 指装有 `scripts/requirements-agent.txt` 四个包的 Python 3.12 环境；`LOG` 指 `logs/akit_26-12-08_14-24-58.wpilog`。测试日志位于被 Git 忽略的 `logs/` 目录。

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-001 | `$AGENT_VENV/bin/python -I scripts/wpilog_query.py fields $LOG --match FusedPose` | 只列出 `/RealOutputs/Localization/FusedPose`，类型 `struct:Pose2d`，3834 个样本；表头显示起止时间 2775533.747634 s 到 2775617.211218 s |
| FR-002 | `$AGENT_VENV/bin/python -I scripts/wpilog_query.py values $LOG --field /RealOutputs/Drive/Request` | 4 行，依次为 Idle、Velocity、Idle、Velocity，时刻依次为 2775535.75304、2775587.961449、2775592.431484、2775597.99112 s |
| FR-002 | `$AGENT_VENV/bin/python -I scripts/wpilog_query.py values $LOG --field /Vision/Frames/Frames` | 首个样本有 3 帧；第 1 帧 `tagCount` 为 5、`distance` 约为 5.2156、`solve` 为 MULTITAG |
| FR-002 | `$AGENT_VENV/bin/python -I scripts/wpilog_query.py values $LOG --field /DriverStation/Enabled --field /RealOutputs/Localization/FusedPose --start 2775590 --out /tmp/enabled.csv`，再用工作区搭建 §5.2 的 SDK 片段读取同一个日志的 `/DriverStation/Enabled` | CSV 中 2775592.431484 s 之前的行 Enabled 列为 true，之后的行为 false；SDK 片段读到的 4 个样本与 CSV 的变化时刻一致 |
| FR-003 | `$AGENT_VENV/bin/python -I scripts/wpilog_query.py stats $LOG --field /RealOutputs/Drive/Request` | Idle 出现 2 次、合计 57.768045 s；Velocity 出现 2 次、合计 23.690133 s |
| FR-003 | `$AGENT_VENV/bin/python -I scripts/wpilog_query.py stats $LOG --field /RealOutputs/Localization/FusedPose` | `translation.x`、`translation.y`、`rotation.value` 三列各 3834 个样本，每列的最小值不大于中位数，中位数不大于最大值 |
| FR-004 | `$AGENT_VENV/bin/python -I scripts/wpilog_query.py where $LOG --cond "/DriverStation/Enabled == true"` | 2 个区间：2775587.951433 s 到 2775592.431484 s（4.480051 s），2775597.981443 s 到 2775617.211218 s（19.229775 s）；合计 23.709826 s |
| FR-004 | `$AGENT_VENV/bin/python -I scripts/wpilog_query.py where $LOG --cond "/DriverStation/Enabled == true" --cond "/RealOutputs/Drive/Request == Velocity"` | 2 个区间，起点为 2775587.961449 s 和 2775597.99112 s，终点与上一行相同 |
| FR-005 | `$AGENT_VENV/bin/python -I scripts/wpilog_query.py events $LOG` | 每个事件占一行；包含 2775587.951433 s 的 INITIALIZE `TeleopDrive`（占用 Drive）和 2775592.431484 s 的 INTERRUPT `TeleopDrive`（中断者 cancel/mode-change） |
| FR-006 | `$AGENT_VENV/bin/python -I scripts/wpilog_query.py replay-compare logs/akit_26-12-08_14-24-58_replayed.wpilog` | 91 对输出中 83 对一致；8 对有差异：`Console`、`Scheduler/Events` 和 `Lights/Regions/` 下的 6 个字段；`Scheduler/Events` 的首个分歧时刻为 2775587.951433 s；`Localization/FusedPose` 的 3833 个样本全部一致；`Simulation/GroundTruth`、`Simulation/TrueVelocity` 等 11 项列为未比较 |
| FR-007 | `grep -n wpilog_query .agents/skills/frc-observe/SKILL.md docs/guidance/workspace-setup.md` | 两处文档都写明运行命令和子命令用途 |
| FR-007 | `uvx ruff check scripts/` | 无错误 |

暂不验证：

- 实车日志：本次没有新取实车日志；脚本按文件读取，不区分日志来源。
- Windows 和 Linux：只在本机 macOS 运行。
- 实时 NetworkTables 采集：不属于本方案。

执行结果（2026-12-09，macOS，分支 `feature/log-observation-scripts`）：12 项全部符合预期。

- FR-001～FR-006 的 10 行命令：输出与预期一致。第 4 行的交叉核对用 SDK 直接读取到的 4 个 `/DriverStation/Enabled` 样本，变化时刻与 CSV 一致。回放比较的 8 对分歧输出为 `Console`、`Scheduler/Events` 和 `Lights/Regions/` 下 6 个字段。
- FR-007 的文档检查：`frc-observe/SKILL.md` 和 `workspace-setup.md` 各有 2 处提到 `wpilog_query`。
- FR-007 的 Ruff 检查：`All checks passed!`。
- 验证时 `$AGENT_VENV` 指本机的 `/private/tmp/frc1778-observe-env`，日志用主工作区 `logs/` 下的绝对路径。
