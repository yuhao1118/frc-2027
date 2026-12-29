# 验证计划

本轮只做定向验证，结果见[带图报告](report.md)。本地用 JDK 25 和已缓存的依赖，在仓库根目录运行。每次只启动一个整车进程，先确认 5810 端口空闲。

| 需求 | 检查 | 判据 |
| --- | --- | --- |
| FR-1 | 对照 HEAD、MERGE_HEAD 和实际暂存内容 | 无未解决冲突、意外删除、旧包重复或旧工作区独有改动。保留主线场地、导航、OpMode 和测试分级 |
| FR-1 / FR-3 | 格式、编译、物理库、测试发现和场景列表 | 主程序、两车型、测试及整车场景均能编译，五个 SubZero 场景可选 |
| FR-2 | 按真实输入快照及根图分别验证，补同场两车的装配测试 | Back 各自寻路或换侧，A、RB 不重叠。Start 不改朝向。切模式、选择目标与动作时机符合两种布局 |
| FR-2 | 交接前后松 RT、按住 B、换目标、持按与掉线 | 无料退出，确认持料后继续交接。B 松开且就绪才退出，切换先回收，断连停车，恢复要重新请求 |
| FR-3 | 同一场地的两个独立进程各跑一次 SIM 和同版 REPLAY | 输入会话完成，活动中物理记录有效，真实输出与重算一致。核对两端时间、调度事件、动作结果和停车。仿真真值只在源日志判读 |

## 定向检查

```sh
git ls-files -u
git diff --cached --check HEAD
git diff --cached --check MERGE_HEAD
git diff --cached --stat HEAD
git diff --cached --stat MERGE_HEAD
./gradlew --offline --max-workers=1 --continue :spotlessCheck :compileJava :compileTestJava :simtestClasses :simulation:buildPhysics \
  :simulation:test --tests '*ArticulatedBodyTest' \
  :test --tests 'combata.world.WorldOptionsTest' \
  --tests 'combata.world.ImpactCarTest.sideImpactIsOptInOnReefscape' \
  --tests 'combata.installation.MaterialSimulationTest' \
  --tests '*SubzeroModelTest' \
  --tests 'ctre.MotorDirectionTest' \
  --tests 'ctre.PhoenixSwerveTest' \
  --tests '*ElevatorResetTest' \
  --tests '*PowerManagerTest.missingTool*' \
  --tests '*PowerDistributionSimTest' \
  --tests 'frc.robot.controls.DriverIOGamepadTest' \
  --tests 'frc.robot.superstructure.SuperstructureTest' \
  --tests 'frc.robot.RobotContainerTest' \
  --tests 'frc.robot.SimHardwareTest' \
  --tests '*MixedVisionTest.reefscape' \
  --tests '*GamePieceStateTest.handoff*' \
  --tests '*RobotComponentStateTest' \
  --tests '*MechanismKinematicsTest' \
  --tests '*ReefGeometryTest' \
  --tests '*ArmQueriesTest' \
  --tests '*IntakeQueriesTest'
./gradlew --offline --max-workers=1 :simScenarios
./gradlew --offline --max-workers=1 :jar -Pworld=2025
jar tf build/libs/frc-2027.jar
```

上面的 Git 命令在解决冲突后、提交前运行。复核已提交版本时，可用 `git diff --check <合并提交>^1 <合并提交>` 对照原 1778，用 `^2` 对照 main #34。

检查打包清单。选图为 2025，正式 JAR 不应包含 `combata/`、`subzero/`、`org/frcsim/` 或桌面 `SimHardware` 服务。与整车测试使用的 `simhardware` 类目录对照。

## 整车与回放

```sh
./gradlew --offline --max-workers=1 :simAcceptance -Pworld=2025 -PsimRobot=subzero-2025 -Pscenario=subzero-handoff -Dfrc.sim.vision.streams=false --no-build-cache
./gradlew --offline --max-workers=1 :simAcceptance -Pworld=2025 -Pscenario=pathfind-teleop -Dfrc.sim.vision.streams=false --no-build-cache
```

对每个场景，将输出中 `log=` 后的绝对路径赋给 `log`，不要再指定场地、车型或输入。查询用[项目观测环境](../../docs/guidance/workspace-setup.md)。

```sh
AKIT_LOG_PATH="$log" ./gradlew --offline --max-workers=1 :run --no-build-cache
python -I scripts/wpilog_query.py replay-compare "${log%.wpilog}_replayed.wpilog"
```

用 [AdvantageScope](../../dashboards/advantagescope/README.md#subzero-2025) 查看两份源日志。核对 SubZero 的四页布局、交接后的持料归属和默认车的 Back 寻路。按[日志边界](../../docs/reference/logging.md#回放与数据边界)解释末拍与未配对项。事件字符串不同须逐条比较时间戳、数组顺序和 JSON 字段值。

## 本轮以外

完整验收按[开发分级](../../docs/guidance/development.md#改动后跑哪些测试)执行 `build :simChecks -PtestTier=withSpecial --continue`、默认 teleop、主线导航与 [SubZero 全部场景](../../docs/reference/verification-scenarios.md#subzero-2025)。本轮不将编译或场景发现计作整车通过，不替代实车、历史日志兼容或其他平台验证。
