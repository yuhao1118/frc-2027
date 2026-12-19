# 测试计划

在 macOS arm64、Java 25 上执行 `./gradlew spotlessCheck build simChecks`。整车场景用 `./gradlew simAcceptance -Pscenario=名称`，逐次检查新源日志。

- 先运行 `simScenarios` 核对注册。用 `odom-brief`、`odom-loss`、`drive-pause` 各跑两次。必须从有效采样和已运动起步，核对源日志实际异常时长和影响。长缺样检查首次失效和释放后的全段，其他场景执行原终点判据。
- 正常 `straight`、`arc`、`restart` 复测模型、正常跟随和重启。对三种扰动逐一回放，核对自动/定位结果与调度。未验证外界接触、真车堵转或厂商故障码。

依[验收操作](../../docs/guidance/acceptance.md)用原生 REPLAY 重算，核对关键输出与调度事件的时刻、顺序和字段。区分仿真真值和回放输出。其他平台与实车不在本轮验证范围。
