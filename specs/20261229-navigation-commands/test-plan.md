# 验证计划

[需求](spec.md) · [验收操作](../../docs/guidance/acceptance.md) · [标准场景](../../docs/reference/verification-scenarios.md#动态寻路)

| 范围 | 动作和通过条件 |
| --- | --- |
| FR-1 | 对照基线和当前源码，查四个构造点、命令执行、退出和容器关闭。用 `javap -public` 确认 Navigator 不再暴露执行方法和资源，`jdeps -verbose:class -filter:none` 查编译后命令包无根入口引用。 |
| FR-2 | `./gradlew build :simChecks -PtestTier=withSpecial --continue`。重点核对 NavigatorTest、RobotContainerTest 的候选重试、单门预算、多圈交轨、取消、重调度及过门通知。 |
| FR-2 | 练习场串行跑 `./gradlew :simAcceptance -Pworld=practice -Pscenario=名称 -Dfrc.sim.vision.streams=false`。单点 Auto 和 Back 分别用 pathfind-auto、pathfind-teleop，停稳在 (15.2, 4, 0°)。pathfind-cancel 加 `-Dfrc.sim.pose=5,4,0` 验证接管、取消与重按。pathfind-three-post 和 restart 看 16 门、六圈和第 8 门中断后重新启动。原断言和日志判定均须通过。 |
| FR-2 | 各场景用 `AKIT_LOG_PATH=源日志绝对路径 ./gradlew run`，用 `scripts/wpilog_query.py replay-compare` 比较源与回放，查导航、底盘和调度事件。以本次 AdvantageScope 截图说明代表场景。 |
| FR-3 | 由根规则到设计 Skill 和指南，走读基线的两个寻路工厂与正常的机构闭包或状态回调。查模块、架构、状态表和本次文档链接。 |

这次不改地图、搜索算法、门控、时序、硬件或输入格式，选共用流程的正常与中断场景，不重复年度选图矩阵。实车、部署、远端 CI 未安排。
