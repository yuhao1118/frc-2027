# 测试计划

在 macOS arm64、Java 25 上执行 `./gradlew spotlessCheck build simChecks`。整车场景用 `./gradlew simAcceptance -Pscenario=名称`，逐次检查新源日志。

- FR-1 核对 `back` 首尾与速度。运行 `straight` 及自动测试，既有直线与弧线仍是独立选项。
- FR-2 在 `example` 追踪根图、两次跟随、请求完成与返程顺序。额外在等电梯时禁用，验证取消后不再启动返程。原调度测试覆盖替换、超时和不连续。
- FR-3 检查蓝方 (4, 2) 和 (2, 2) 两端的融合位姿、模型真值和停车，续段期间不搬动模型。检查整段结果及回放。

依[验收操作](../../docs/guidance/acceptance.md)用原生 REPLAY 重算，核对关键输出与调度事件的时刻、顺序和字段。区分仿真真值和回放输出。其他平台与实车不在本轮验证范围。
