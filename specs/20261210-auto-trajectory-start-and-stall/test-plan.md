# 测试计划

范围：仿真里重置位姿时摆放模型。验证在 macOS 进行。实车逻辑没有改动，不验证实车。

命令在仓库根目录执行。SIM 运行指按 README 启动仿真、在 DS 选择路线并使能；agent 用项目外的临时运行脚本完成同样的操作（`frc.sim.pose` 指定模型初始位置，脚本不提交）。仿真里的采样中断多出现在程序启动后 1–2 s，所以每次运行在启动至少 3 s 之后再使能。

| 需求 | 验证命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-001 | SIM 以 `frc.sim.pose=0,0,0` 启动，使能 straight 和 arc | 使能时 `Simulation/GroundTruth` 和 `Localization/FusedPose` 都到起点；运行中两者位置相差不超过 0.05 m、朝向相差不超过 1°；`Auto/Result=SUCCESS` |
| FR-001 | 一轮结束后不重启程序，再次使能同一路线 | 同上，`Auto/Result=SUCCESS` |
| FR-001 | SIM 以 `frc.sim.pose=2,2,90` 启动，使能 straight | 同上 |
| FR-002 | SIM 以 `frc.sim.pose=2,2,0` 启动，straight 和 arc 各运行至少 5 次 | 没有出现采样中断的运行（全程 `Drive/Healthy` 为真）都是 `Auto/Result=SUCCESS`；这些运行中 `Drive/RequestedVelocity` 的合速度没有达到 3 m/s，中途没有降到 0.1 m/s 以下 |
| FR-002 | SIM 以 `frc.sim.pose=0,0,0` 启动，straight 和 arc 各运行至少 5 次 | 同样满足上一行；两种启动方式的最高合速度相差不超过 10% |
| FR-003 | `./gradlew test --tests "frc.robot.subsystems.drive.DriveIOSimTest"` | 新增用例通过：模型初始朝向 90°，调 `resetPose` 到朝向 0° 的位姿后，`modelPose()` 等于该位姿，重置前后 `rawHeading` 相差不超过 2° |
| 全部 | `./gradlew build` | Spotless 检查通过，全部测试通过 |
| 回放 | 对“从 2,2,0 启动”的一次 SIM 运行做原生回放 | `Auto/Result`、`Drive/RequestedVelocity`、`Localization/FusedPose` 与源日志一致 |
| FR-004 | 阅读 spec「影响范围」一节列出的文档 | 不再有“重置不移动仿真真值”的描述 |

暂不验证：

- 实车：逻辑没有改动，也没有操作实车。
- Windows 和 Linux：只在本机 macOS 运行。
- 带搬模型的 SIM 运行的回放：回放没有模型可搬（见 spec 2.2 节）。
- 终点蠕动后超时：原因未查明，不在本任务范围；FR-002 的多次运行中如果出现，如实记录次数。

执行结果（2026-12-10，macOS，分支 `fix/auto-trajectory-jerk`，基线 `ad37a76`）：

- FR-001、FR-002 的仿真运行：最后一轮共 65 次使能。摆放全部生效（使能后 0.06 s 真值和估计都在起点）。出现采样中断的运行单独记录：改动后 50 次里 24 次，`main` 上 15 次里 8 次。没有中断的运行，各启动方式最高合速度 1.52–1.57 m/s。straight 改动后 25 次全部 `SUCCESS`；arc 改动后 25 次里 11 次 `TIMEOUT`（`main` 上 7 次里 3 次），原因是终点朝向稳定判据，属于已知问题。
- FR-001 的数值门槛（运行中位置差不超过 0.05 m、朝向差不超过 1°）没有全部达到：位置差超出 14 次，朝向差超出 8 次，都出现在 arc 路线或有采样中断的运行里。
- FR-003：`./gradlew test --tests "frc.robot.subsystems.drive.DriveIOSimTest"` 通过。新增的 `placementDiscardsFramesRenderedAtOldPose`（`VisionSimTest`）通过，去掉丢弃逻辑后失败。
- 全部：`./gradlew spotlessApply build` 通过，101 个测试全部通过。
- 回放：从 2,2,0 启动的一次 straight 运行，回放后 94 对输出中 92 对一致，不一致的只有 `Console` 和 `Scheduler/Events`；回放中 `Auto/Result=SUCCESS`。
- FR-004：文档已同步，不再有“重置不移动仿真真值”的描述。
- AdvantageScope 截图没有做：验证时用户正在使用 AdvantageScope，没有接管界面。
