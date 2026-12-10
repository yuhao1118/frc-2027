# 测试计划

范围：联盟变换、对位练习点换边与自动预览。普通测试、仿真和回放在任务工作区的 macOS 上执行；实车、Windows 和 Linux 不在本次范围。

命令从任务工作区根目录执行，JDK 按 [环境与依赖](../../docs/guidance/environment.md) 设置：

```sh
export JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha7/jdk
```

## 1. 代码检查

```sh
# FR-005：三条命令都无输出
grep -rn "mirrorY" src/main/java AGENTS.md docs .agents
grep -rn -E "按场长镜像|红蓝镜像变换" src/main/java AGENTS.md docs
grep -rn "FieldTransforms.mirror(" src
```

## 2. 普通测试

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| 全部 | `./gradlew spotlessApply build` | 格式、编译和全部普通测试通过 |
| FR-001 | 构建中的 `FieldTest` | 红方轨迹每个采样点与蓝方关于场心对称，角速度不变 |
| FR-001、FR-002 | 构建中的 `FollowTrajectoryTest`、`FieldTest`、`DriveAssistTest` | 红方起点在对位练习点和轨迹上都位于红方半场；连续换边两次回到原位姿 |

## 3. 仿真

仿真由项目外的临时入口启动真实 `Robot`，用官方 `DriverStationSim` 注入联盟与 OpMode（`setAllianceStationId`、`setOpMode`、`setEnabled`），不另写控制逻辑。

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-003 | 联盟 Red、OpMode 选 `straight`，保持禁用约 2 秒 | 禁用期间 `Auto/Trajectory` 的第一个点约为 (14.54, 6.07)，最后一个点约为 (12.54, 6.07) |
| FR-001、FR-003 | 接着自动使能约 6 秒 | `Auto/Trajectory` 与禁用期间一致；`Simulation/GroundTruth` 从约 (14.54, 6.07) 驶向 (12.54, 6.07)；`Auto/Result` 为 `SUCCESS` |
| FR-001 | 联盟 Red、OpMode 选 `arc`，使能约 6 秒 | `Auto/Result` 为 `SUCCESS`，终点约为 (12.54, 5.07) |
| FR-004 | 联盟 Blue、OpMode 选 `straight`，使能约 6 秒 | `Auto/Trajectory` 从 (2, 2) 到 (4, 2)；`Auto/Result` 为 `SUCCESS` |
| FR-003 | AdvantageScope 3D 场地查看红方日志的 `Auto/Trajectory` | 轨迹显示在红方半场；截图保存到 `.trae/` |

暂不验证：实车、Windows 和 Linux。本次不改硬件访问和平台相关代码。

## 4. 回放对照

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-001、FR-003、FR-004 | `AKIT_LOG_PATH=<红方仿真日志> ./gradlew run` | 生成 `<源日志>_replayed.wpilog` |
| FR-001、FR-003、FR-004 | `~/.local/share/frc-agent-venv/bin/python -I scripts/wpilog_query.py replay-compare logs/<源日志>_replayed.wpilog` | `Auto/` 下各字段与源日志一致 |

执行结果（2026-12-10，macOS）：

- 代码检查：FR-005 的三条命令均无输出。
- 普通测试：基线首次构建 100 项中 1 项失败（`DriveIOSimTest.nativeAdvanceAndModuleTargetsProduceTracking`，与本次改动无关，单独重跑两次通过）。改动后 `./gradlew spotlessApply build` 通过，103 项测试，失败、错误和跳过均为 0；新增的 3 项都在 `FieldTest`。
- 仿真：三个场景都通过项目外的临时入口完成，每个场景一份日志，保存在 `.trae/evidence/alliance-flip/<场景>/`。

  | 场景 | 禁用期间的 `Auto/Trajectory` | 使能后的结果 | `Simulation/GroundTruth` 终点 |
  | --- | --- | --- | --- |
  | Red + `straight` | 从 (14.541, 6.069) 到 (12.541, 6.069) | `SUCCESS`，轨迹与禁用期间一致 | (12.526, 6.070)，朝向 179.95° |
  | Red + `arc` | 从 (14.541, 6.069) 到 (12.541, 5.069) | `SUCCESS` | (12.558, 5.079)，朝向 −121.1° |
  | Blue + `straight` | 从 (2, 2) 到 (4, 2) | `SUCCESS` | (3.994, 2.000) |

- 回放对照：三份日志各回放一次，每份比较 94 对输出。`Auto/` 下各字段全部一致，`Drive/PoseReset` 也一致。有分歧的输出只有 `Console`、`Scheduler/Events`（`red-arc` 与 `blue-straight`）和 `Driver/ForwardDirection`（两份红方日志：工具报 1 个样本未配对，导出的采样时刻与数值两份完全相同）。
- AdvantageScope 截图：未完成。桌面自动化操作 AdvantageScope 没有成功，按用户要求停止，没有产出截图；用户自行验证并确认逻辑正确。
