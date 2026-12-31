# 比赛部署与日志验收

独立开发分支 `codex/event-deploy`，基线 `7907cccd3616baba74e286b7385cdcce5e04e896`。macOS 27.3 arm64、JDK 25、Gradle 9.4.1、RobotPy 2027.1.0b1。本地验收累计约 3 分半，含任务图、构建、样本、日志判读和复核。按授权以草稿 PR 交付，等待 review。

## 验收结果

| 范围 | 操作与实测 |
| --- | --- |
| FR-1 部署顺序 | `./gradlew --dry-run :deploy` 显示只把快照挂到编译前会晚于停旧程序。增加目标发现依赖后，`./gradlew --offline --dry-run deploy` 确认首项为 eventDeploy，随后发现目标，生成版本早于 compileJava。全程跳过实际部署 |
| FR-1 离线提交 | 无远端的临时 Git 仓库只加载 Java、GVersion 和同一段快照配置，样本 deploy 只依赖编译。虚构比赛分支上两次变更产生不同本地提交，生成 SHA 各自匹配，干净重试沿用第二次提交。忽略的 logs、build 没有进入快照。拒绝提交的钩子令 eventDeploy 失败，HEAD 不变。单跑 stageDeploy、eventDeploy 和在 eventual 分支跑样本 deploy 均未提交 |
| FR-1、2 普通测试 | `./gradlew --offline --max-workers=2 build :simChecks -PtestTier=required --continue` 通过，约 79 秒。主工程 252、物理库 19、模拟驾驶站 8 项，零失败或跳过。Spotless 和打包通过。JAR 内 BuildConstants 含本分支、基线 SHA 和 DIRTY=1 |
| FR-2 SIM | `./gradlew --offline --max-workers=1 simAcceptance -Pscenario=teleop -Dfrc.sim.vision.streams=false` 通过，约 12 秒。会话 `teleop-8ec09ca7` 的源日志含完整基线 SHA、分支、Uncommitted changes、提交时间和构建时间，保留 SIM 和标定版。使能期间 Overflow 保持开局值 495，丢时为 0。无 FMS，查询未列为比赛 |
| FR-2 REPLAY | 同一份源日志经 `AKIT_LOG_PATH` 和 `./gradlew --offline run` 原生重算。回放日志保留源 SIM 构建时间 03:36:25 UTC，独立记录 REPLAY 构建时间 03:36:55 UTC，两侧 SHA 均为基线，重算调度事件字段有 14 个样本。只核对版本归属 |
| FR-3 场次定位 | RobotPy DataLogWriter 写临时样本。对目录运行 `matches --match Q12` 得到两队共 8 个区间。改名的 6766 文件中原赛使能 4–8、9–12 秒，重赛 1 为 18–23 秒，进一步用 events 查到 19 秒的初始化。12429 旧记录缺版本标为 ?。Q11、E12、断开 FMS、SIM 和改名的回放副本均未混入。坏文件提示后继续读其他文件。Ruff 检查和格式通过 |

## 入口与边界

- 从 README 下载入口进入 [Git 规范](../../docs/guidance/git-workflow.md#比赛分支与部署快照)，工作台与命令行共用根 [build.gradle](../../build.gradle)。原生 GVersion 生成物与日志均在忽略目录。只打包不会提交。下一场沿用同一逻辑，不必改代码。
- 「Q12 有问题」从根规则进入 [frc-observe](../../.agents/skills/frc-observe/SKILL.md)，按[查询示例](../../docs/guidance/workspace-setup.md#按场次找比赛日志)读取源文件，按[日志字段](../../docs/reference/logging.md#比赛场次与构建版本)核实身份。训练日志直接按事件查。入口做了静态走读，脚本实测，未做新会话测试。
- 对照改动及新增文件核对了快照、Robot.recordMetadata 和查询入口，未新增服务、持久索引或临时测试文件。未创建正式赛事分支，未合入 main。未操作实车，现场 SFTP、FMS、下载和 Windows、Linux 未验证。
