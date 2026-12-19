# 蓝角生产基线与场心迁移演练

**结论**　当前 2026 焊接场地的原点与换边约定得到保留。若误将同场地的新版布局直接交给旧代码，装配即报错。红方从正式驾驶站选项完成直线与弧线，两次都满足停车判据。场心布局只用作测试输入，2027 实际场地仍待发布后核对。

## FR-1、FR-2　同一物理场地

- macOS arm64、Java 25、基线 `59b67ff`。先运行 `./gradlew test --tests 'frc.robot.field.*'`，11 项通过。WPILib alpha-8 与[固定上游布局](research.md)显示相同尺寸、32 个相同 ID、相同原点偏移属性。按 (L/2, W/2, π) 作相对位姿后，所有标签的三维平移和旋转逐个吻合。将场心版送入旧装配或把场宽增大 10 cm 均被拒绝。
- 实际 straight、arc 的红蓝轨迹逐个样本检查，坐标变换后机器人相对速度一致，局部接近点保持不变。WPILib 与 Choreo 的场宽分别 8.069 和 8.0692 m，布局约束保留原 1 mm 容差。整车的目标预期按 Choreo 精确尺寸计算。
- 新版 JSON 和许可证与上游文件逐字节一致。`jar tf build/libs/frc-2027.jar` 确认两者仅随既有源码备份写入 `backup/src/test/resources/field/`，不在运行时的 `/field/` 路径。生产没有第二个坐标转换器。
- 首次全量构建 217 项中 1 项失败，原 `DriveIOSimTest.steeringAtZeroWheelSpeedKeepsChassisStill` 在 0°/0° 目标超时。右前与左后约 −179.65° 和 179.65°，连接为真，设备未复位。此前有 Phoenix 信号过期警告，因果未证实。原参数单项复测通过，`./gradlew spotlessCheck build simChecks simScenarios` 复测 217 项普通测试、6 项驾驶站检查均通过。未改底盘代码、限时或容差。

## FR-3　红方操控与终点

使用 `./gradlew simAcceptance -Pscenario=名称`。每轮由模拟驾驶站在禁用阶段选择正式 OpMode，核对启动区间每帧为红方 1 号站。下表为 `.trae/acceptance/<名称>-<编号>…/source.wpilog` 的原始时刻。第一轮后增加模型到达起点、弧线逆时针的断言，第二轮再验。

| 场景 · 编号 | 启动区间，秒 | 停车真值误差峰值 | 融合误差峰值 |
| --- | --- | --- | --- |
| straight-red · 8c9a3a99 | 338710.147–338712.979 | 0.68 cm，0.011° | 0.79 cm，0.006° |
| straight-red · 5ae45fd6 | 338846.850–338849.672 | 0.81 cm，0.007° | 0.85 cm，0.002° |
| arc-red · 0d8e96bb | 338719.103–338722.116 | 1.26 cm，0.851° | 1.28 cm，0.757° |
| arc-red · b6a4979d | 338855.862–338858.882 | 1.33 cm，0.705° | 1.22 cm，0.591° |

![红方弧线的模型真值与参考坐标以及停车状态](assets/arc-red.png)

arc-red 0d8e96bb，图中 +2.50 至 +5.51 s 为日志相对时间。左轴 X，右轴 Y，单位 m。红方起点 (14.541, 6.0692, π)，目标 (12.541, 5.0692, 1 + π)。光标 +5.33 s 处真值 (12.5321, 5.0603)，Drive 已 Idle。逐帧另核实成功前连续 100 ms 的停车窗口和结束后保持停车。直线目标为 (12.541, 6.0692, π)。

## FR-4　回放与下一次迁移

- 以上四份源日志逐一运行 `AKIT_LOG_PATH=源日志 ./gradlew run`，每份 `scripts/wpilog_query.py replay-compare` 比较 118 对输出，差异仅 Console 或调度 JSON 键序。时刻、顺序和解析内容共 56 条事件一致，每份另有 12 个单侧字段。真值在原 SIM 取证。抽查 b6a4979d 的 RealMetadata 与 ReplayMetadata，布局均为 FRC_2026_REBUILT_WELDED，原点均为 BLUE_CORNER。
- 蓝方回归全部通过，包括 straight d1ab388c、arc 5e838b86、restart 629d43f6、disable 9452a0bd、teleop 4956277f、elevator 20132e52。
- 变更位置与[计划](plan.md)一致。更换布局时按[迁移清单](../../docs/reference/coordinates-config.md#场心坐标迁移清单)成套检查。切换联盟时沿用同一布局。旧日志缺字段时回查原版本。SIM 首段会重置模型，不验证实车摆放精度。未升级依赖、部署或验证其他平台和实车。验收进程已退出，保留本机源日志和随文截图。
