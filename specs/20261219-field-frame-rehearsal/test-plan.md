# 测试计划

在 macOS arm64、Java 25 上执行 `./gradlew spotlessCheck build simChecks`。整车场景用 `./gradlew simAcceptance -Pscenario=名称`，逐次检查新源日志。

用 Field 相关测试核对布局、边界、换边、实际路线和机器人局部量。运行 `simScenarios`，对 straight-red 与 arc-red 各验证两次，检查 /DriverStation/AllianceStation 以及首末位姿、速度、停车和元数据。对照蓝方 straight、arc、restart 和其他既有场景。保留首个失败及同参数复测结果。

依[验收操作](../../docs/guidance/acceptance.md)用原生 REPLAY 重算，核对关键输出与调度事件的时刻、顺序和字段。区分仿真真值和回放输出。其他平台与实车不在本轮验证范围。
