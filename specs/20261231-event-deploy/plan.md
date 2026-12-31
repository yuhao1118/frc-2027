# 实施计划

## 从部署到日志

1. **FR-1** 在根 `build.gradle` 接回模板 GVersion 插件与 `eventDeploy`。工作台使用 `:deploy`，命令行使用 `deploy`。按 Gradle 实际任务图判断根部署，排除 `stageDeploy` 等本地任务。只在比赛分支用本机 Git 收齐非忽略变更，检查冲突和提交结果。让 SystemCore 目标发现和 `createVersionFile` 都依赖快照，避免 Git 失败前已经停止车上程序。`compileJava` 使用已有忽略目录 build 内生成的 `frc.robot.BuildConstants`。不上车的构建也生成身份。
2. **FR-2** 在 `src/main/java/frc/robot/Robot.java` 的 `recordMetadata` 写入模板字段。沿用 WPILOGWriter 与框架的 RealMetadata、ReplayMetadata 分流。现场用提交后的干净工作区和源日志确认。分支尖端可能已变化，部署尝试也可能失败。
3. **FR-3** 在 `scripts/wpilog_query.py` 增加 `matches`，复用 DataLogReader、同刻合并与 CSV。仅保留定位相关列，按 FMS 身份和驾驶站状态改变切段，用该文件的秒数继续查 events、where、values。重算副本不能形成额外实车场次。不同文件的秒数没有共同原点。
4. **FR-4** README 与根 AGENTS 分发比赛部署和场次问题。`docs/guidance/git-workflow.md` 维护分支与快照，`environment.md`、`workspace-setup.md` 和 `src/main/deploy/README.md` 同步工具和入口。`docs/reference/logging.md` 解释证据，`.agents/skills/frc-observe/SKILL.md` 串起本地与授权取数。

新增赛事只换分支，保持取数逻辑。以后变更文件命名不影响定位。相比按文件名建表，直接读候选文件即可覆盖一份日志内的多次使能，无需新增运行时服务或控制线程。
