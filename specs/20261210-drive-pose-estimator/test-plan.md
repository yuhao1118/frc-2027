# 测试计划

范围：位姿估计器的归属与接口、视觉融合入口、容器装配、日志键和文档。普通测试和仿真在任务工作区的 macOS 上执行；实车、Windows 和 Linux 不在本次范围。

命令从任务工作区根目录执行，JDK 按 [环境与依赖](../../docs/guidance/environment.md) 设置：

```sh
export JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha7/jdk
```

## 1. 代码检查

```sh
# FR-001：两条命令都无输出
grep -rln "Localization" src/main/java
ls src/main/java/frc/robot/localization
# FR-001：只命中 Drive.java
grep -rn "new DrivePoseEstimator(" src/main/java
# FR-002：只命中 Drive.java 和 Vision.java
grep -rn "addVisionObservation" src/main/java
# FR-003：无输出
grep -n "localization\|Localization" src/main/java/frc/robot/RobotContainer.java
# FR-006、FR-007：无输出
grep -rn "Localization/" AGENTS.md ARCHITECTURE.md README.md docs dashboards scripts .agents src
```

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-001 | 第一组两条命令 | 无输出 |
| FR-001 | 阅读 `Drive.java` | 没有 `localization()`；`getPose`、`addVisionObservation` 等接口与 [实施计划](plan.md) 一致 |
| FR-002 | 第三条命令；阅读 `Vision.updateInputs()` | 命中 `Drive.java` 和 `Vision.java`；`Vision.updateInputs()` 调用 `drive.addVisionObservation` |
| FR-003 | 第四条命令 | 无输出 |
| FR-006、FR-007 | 第五条命令 | 无输出 |

## 2. 普通测试

基线：未改代码时 `./gradlew build` 通过，98 项测试。

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-001 至 FR-005 | `./gradlew spotlessApply build` | 格式、编译和全部测试通过，用例数为 98 |
| FR-005 | 构建中的 `RobotContainerTest` | `defaultCommandUsesFreshInputsAndStopsWhenDisconnected`、`disabledCancelsMotorCommandButKeepsBothSensorSubsystemsRunning` 通过 |
| FR-002、FR-004 | 构建中的 `DrivePoseEstimatorTest`、`VisionTest`、`FrameObservationTest` | 多标签只在禁用时播种、CONSTRAINED 帧只融合平移、重复帧和乱序帧不重复融合、reset 后拒绝旧观测等用例通过 |

## 3. 回放对照

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-004 源日志 | 把 `.trae/evidence/localization-ownership/after-source.wpilog` 复制到任务工作区的 `logs/`。它由 `main` `349d017` 的代码录制，含视觉融合 | `Localization/Quality` 出现过 `VISION` |
| FR-004 回放 | `AKIT_LOG_PATH=logs/after-source.wpilog ./gradlew run` | 生成 `logs/after-source_replayed.wpilog` |
| FR-004 判定 | 对每个字段运行 `~/.local/share/frc-agent-venv/bin/python -I scripts/wpilog_query.py values <日志> --field <字段路径> --out <csv>`。源日志取 `/RealOutputs/Localization/<字段>`，回放日志取 `/ReplayOutputs/Drive/<字段>`，比较两份 CSV 的数值 | 9 个字段逐样本一致 |
| FR-004 其余输出 | `~/.local/share/frc-agent-venv/bin/python -I scripts/wpilog_query.py replay-compare logs/after-source_replayed.wpilog` | 除上面改名的一组字段外，其余同名字段零分歧 |

比较的字段：`FusedPose`、`OdometryOnly`、`Quality`、`FusionParameters`、`RejectedSamples`、`AcceptedVision`、`PredictedPose`、`PredictionHorizonSeconds`、`PredictionInputAgeSeconds`。

`Console` 和 `Scheduler/Events` 不参与判定：上一份 spec 的回放记录里，前者内容不同，后者只是 JSON 键顺序不同。

回放日志里，源日志的输出由改动前的代码算出，回放输出由改动后的代码从同一份原始输入重算。两者一致，说明融合结果没有变化。

## 4. 仿真

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-005 | `./gradlew run -Dfrc.sim.pose=2,2,0`。由项目外的临时入口用官方 `DriverStationSim` 注入：禁用 5 秒，遥控使能 10 秒，禁用 2 秒 | 使能期间 `Drive/FusedPose` 在模型位姿 (2, 2) 附近，`Drive/Quality` 为 `VISION`，`Drive/Healthy` 为 `true`；禁用后 `Drive/Request` 为 `Idle` |
| FR-006 | 用 AdvantageScope 打开 `dashboards/advantagescope/drive.json`，加载上一步的日志 | 机器人显示在 `Drive/FusedPose` 处，与 `Simulation/GroundTruth` 重合；截图保存到 `.trae/` |

未验证项：实车、Windows 和 Linux。本次不改硬件访问和平台相关的代码。

## 执行结果（2026-12-10，macOS）

详细结果见 [验收报告](report.md)。

- 代码检查：第 1 节的命令结果均符合预期。
- 普通测试：`./gradlew spotlessApply build` 通过，98 项测试，失败、错误和跳过均为 0。
- 回放对照：6 个有样本的字段与源日志逐样本一致，三台相机的 `Vision/<相机>/Decision` 一致。同名的其余输出 70 对中 68 对一致。预测的 3 个字段在源日志里不存在，没有比较。
- 仿真：使能期间 `Drive/Quality` 为 `VISION`，`Drive/Healthy` 为 `true`，`Drive/Request` 为 `Idle`；`Drive/FusedPose` 与 `Simulation/GroundTruth` 的最大偏差为 1.7 mm。运行方式是项目外的临时入口，不是 `./gradlew run`。
- AdvantageScope：`drive.json` 导入后位姿绑定显示为新键，截图已保存。3D 画面显示机器人在 `Drive/FusedPose` (2.000 m, 2.000 m)，与 `Simulation/GroundTruth` 重合，截图用的是加了机器人源的布局临时副本；仓库布局原样导入后不显示机器人。`vision.json` 和 `auto.json` 没有打开验证。
