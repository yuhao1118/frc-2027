---
name: frc-run
description: 需要运行 SIM 或 REPLAY 时使用。通过官方 DS 仿真入口选择/使能 SIM 输入、管理进程，把运行信息交给 observe。触发：要跑仿真看行为、跑回放重算控制、需要一段产日志做观测样本。
---

# frc-run：运行仿真与回放

## 触发时机

- 需要在 SIM 中看实际行为、取日志数据再判断结果。
- 需要跑 AdvantageKit 原生 REPLAY，从源日志重算控制。
- 需要产出一段 `.wpilog` 供 frc-observe 读取。

## 先读

- [开发入门](../../../docs/guidance/development.md)：唯一开发主流程与运行入口。
- [工作区搭建](../../../docs/guidance/workspace-setup.md)：4.1 节 HALSIM DS 扩展加载——通过官方 DS 输入需先加载对应平台扩展。
- [README](../../../README.md)：手柄、自动选项与交互仿真操作。
- [标准场景](../../../docs/reference/verification-scenarios.md)：起点、输入、观测字段与结束判据。

## 输入

- 启动条件：模式（SIM/REPLAY）、起点（如 `2,2,0`）、联盟、要跑的自动选项。

## 动作

1. 先停自己持有的旧仿真进程（`./gradlew run` 是持续进程），再改代码或重启；不杀别人的进程。先读当前进程/端口再操作。
2. **SIM**：构建后按 [工作区搭建](../../../docs/guidance/workspace-setup.md) 4.1 节用 `HALSIM_EXTENSIONS` 加载对应平台 `ds_socket` 扩展再 `./gradlew run -Dfrc.sim.pose=<起点>`；裸 `./gradlew run` 只启动 SIM，不默认已加载 DS 扩展（裸 REPLAY 与普通测试日志显示 No extensions found）。SIM 自助输入——通过官方 DS 仿真入口选择自动选项、选联盟、使能/禁用，不另建 DS 服务或驱动。SIM 下 `MatchState` 未知时 `RobotContainer.alliance()` 回退到 `frc.sim.alliance`（默认 `blue`，不返回 `UNKNOWN_ALLIANCE`）；DS 报红则镜像路线。2,2,0 场景保持蓝方即可。
3. **REPLAY**：先停 SIM（Robot 超类会启动 NT4 端口 5810，并行会冲突），再 `AKIT_LOG_PATH=<源日志> ./gradlew run`，源日志原始输入由 `Logger.processInputs` 恢复，控制重算，产出 `_replayed` 日志。
4. 记录运行信息：进程 PID、cwd、NT 端口、产出的 `.wpilog` 路径、起止时间。
5. 验收后 Ctrl+C 停止；代码变化后先停旧进程再重启，不能继续用旧进程验收。

## 输出

- 运行信息：模式、起点、自动选项、使能/禁用时刻、日志路径与时间区间。

## 下一步

- 交给 [frc-observe](../frc-observe/SKILL.md) 读 NT 或 `.wpilog` 取证。
- 运行/观测本身不触发 review；持久改动、目标或范围变化时回 AGENTS.md 走 spec 流程。
