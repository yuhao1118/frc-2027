# 测试计划

范围：定位装配与输入路径、底盘健康停车、视觉播种与融合。普通测试和仿真在任务工作区的 macOS 上执行；实车、Windows 和 Linux 不在本次范围。

命令从任务工作区根目录执行，JDK 按 [环境与依赖](../../docs/guidance/environment.md) 设置：

```sh
export JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha7/jdk
```

## 1. 代码检查

```sh
# FR-001：只命中 RobotContainer.java
grep -rn "new Localization(" src/main/java
# FR-002：三条命令都无输出
grep -rn pendingVision src/main/java
grep -rn queueVisionObservation src/main/java
grep -rn updateLocalization src/main/java
# FR-003：grep 无输出；ls 列出两个文件
grep -rn DriveIO src/main/java/frc/robot/localization
ls src/main/java/frc/robot/subsystems/drive/DrivetrainObservation.java src/main/java/frc/robot/subsystems/vision/VisionObservation.java
# FR-006：两条命令都无输出
grep -rn updateLocalization AGENTS.md ARCHITECTURE.md docs
grep -rn queueVisionObservation AGENTS.md ARCHITECTURE.md docs
```

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-001 | 上面的 FR-001 命令 | 只命中 `RobotContainer.java` |
| FR-002 | 上面的 FR-002 三条命令；阅读 `Drive.readInputs()` 与 `Vision.updateInputs()` | 无输出；两个方法分别调用 `addDrivetrainObservation` 和 `addVisionObservation` |
| FR-003 | 上面的 FR-003 两条命令 | grep 无输出；两个文件都在各自的机构目录内 |
| FR-006 | 上面的 FR-006 两条命令 | 无输出 |

## 2. 普通测试

基线：未改代码的任务分支（`ad37a76`）执行 `./gradlew build` 通过，99 项测试，失败、错误和跳过均为 0。改动后为 98 项：删除了有两次调用的“模块注册顺序”用例，新增一条“多标签只在禁用时播种”用例。

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-001 至 FR-005 | `./gradlew spotlessApply build` | 格式、编译和全部普通测试通过 |
| FR-005 | 上述构建中的 `RobotContainerTest` | `defaultCommandUsesFreshInputsAndStopsWhenDisconnected`、`disabledCancelsMotorCommandButKeepsBothSensorSubsystemsRunning` 通过 |
| FR-002、FR-004 | 上述构建中的 `LocalizationTest`、`VisionTest`、`FrameObservationTest` | 多标签播种、CONSTRAINED 帧只融合平移、重复与乱序帧不重复融合、reset 后拒绝旧观测等用例通过 |

## 3. 回放对照

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-004 基线 | 实施前运行 `./gradlew run -Dfrc.sim.pose=2,2,0`，DS 选 Teleop 使能约 10 秒后禁用，停止程序 | `logs/` 下得到一份源日志，其中 `Localization/Quality` 出现过 `VISION` |
| FR-004 对照 | 实施后运行 `AKIT_LOG_PATH=<源日志> ./gradlew run` | 生成 `<源日志>_replayed.wpilog` |
| FR-004 判定 | `~/.local/share/frc-agent-venv/bin/python -I scripts/wpilog_query.py replay-compare logs/<源日志>_replayed.wpilog` | `Localization/` 下各字段零分歧 |

回放日志里，源日志的输出由改动前的代码算出，回放输出由改动后的代码从同一份原始输入重算。两者一致即说明定位结果不变。

## 4. 仿真

启动方式见 [仿真验证场景](../../docs/reference/verification-scenarios.md) 第 2 节。

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-004、FR-005 | `./gradlew run -Dfrc.sim.pose=2,2,0`，DS 选 Teleop 使能约 10 秒后禁用 | 使能期间 `Localization/FusedPose` 停在模型位姿 (2, 2) 附近，`Localization/Quality` 为 `VISION`，`Drive/Healthy` 为 `true`；禁用后 `Drive/Request` 为 `Idle` |
| FR-005 | 运行中在 AdvantageScope 查看 `Localization/FusedPose` 与 `Simulation/GroundTruth` | 两者位置重合；截图保存到 `.trae/` |

暂不验证：实车、Windows 和 Linux。本次不改硬件访问和平台相关代码。

执行结果（2026-12-10，macOS）：

- 代码检查：FR-001、FR-002、FR-003、FR-006 的命令结果均符合预期。
- 普通测试：`./gradlew spotlessApply build` 通过，98 项测试，失败、错误和跳过均为 0。
- 回放对照：79 对输出中 `Localization/` 下 9 个字段逐样本一致；`Console` 有分歧，`Scheduler/Events` 只是 JSON 键顺序不同。
- 仿真：通过临时入口注入 DS 状态完成。`Localization/Quality` 在 0.15 s 后为 `VISION` 并保持 16.8 s；`FusedPose` 中位数 (2.00009, 1.99995)，`Simulation/GroundTruth` 为 (2, 2)；`Drive/Healthy` 始终为 `true`。
- 未执行：由官方 DS 驱动的交互仿真、AdvantageScope 截图（另有 AdvantageScope 实例在运行，桌面工具无法指定目标窗口）。
