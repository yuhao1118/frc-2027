# 测试计划

- FR-1 核对两份 CTRE 输入仅队号不同。逐轮检查接线、几何、偏置、增益及电流上限。
- FR-2 用 `./gradlew build simChecks` 核对队号选择、FOC 请求、FusedCANcoder、默认电压峰值、供电与手柄输入。对比主线确认底盘 IO、Drive 和 MotorModels 无修改。检查仿真副本不会改写实车参数。
- FR-3 用 `./gradlew simAcceptance -Pscenario=teleop` 检查前进、接管、断连和禁用。按主线核对 PR 范围，不纳入通用文档和路线改动。

区分已有实车驾驶记录和本轮桌面测试。桌面 Pro 仿真只验证正常请求路径，无授权时的回退以 CTRE 文档为依据。
