# 测试计划

在 macOS arm64、Java 25 上执行 `./gradlew spotlessCheck build simChecks`。整车场景用 `./gradlew simAcceptance -Pscenario=名称`，逐次检查新源日志。

- 纯算法测试验证持续时长、候选消失、首尾门、位置突变、反向和过大偏差、慢速、时间断档、重试限速及预算。命令测试结合调度器核对优先级、取消、重新启动和不重复过门。
- 新增 `recovery-brief`、`recovery-release`、`recovery-blocked`、`recovery-cancel`。在正式自动中达到速度后短暂撤销轮组目标。观察真实模型减速、冻结进度、最多一次请求及失败停车或完整停稳，分别重放。另测普通直线、弧线、重启和 #14 的异常场景。

依[验收操作](../../docs/guidance/acceptance.md)用原生 REPLAY 重算，核对关键输出与调度事件的时刻、顺序和字段。区分仿真真值和回放输出。其他平台与实车不在本轮验证范围。
