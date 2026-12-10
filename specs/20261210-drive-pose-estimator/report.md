# 验收报告

分支与基线：`refactor/localization-into-drive`（worktree `.trae/worktrees/drive-pose-estimator`），基线 `main` `349d017`。spec revision：r1。

## 最终行为

- `Drive` 创建并持有 `DrivePoseEstimator`（`subsystems/drive/`，包内私有），对外提供 `getPose()`、`getVelocity()`、`resetPose()`、`addVisionObservation()`、`sampleHeading()`、`poseHealthy()` 和 `posePrecise()`。
- `Vision` 读取输入时调用 `drive.addVisionObservation`；`VisionAssembly` 把 `drive::sampleHeading` 交给视觉 IO。
- `RobotContainer` 只做装配：`DriveAssembly.create(mode, driveConfig, now())`，再把 `Drive` 交给 `VisionAssembly` 和 `lights.installPersistent`。
- 删除的内容：`localization/` 目录、`DrivetrainObservation`、`Drive.localization()`、`DriveIO.addVisionMeasurement` 和 `FakeDriveIO` 中的同名实现、`VisionObservation` 的六参构造、估计器的四参构造。
- 日志键由 `Localization/*` 改为 `Drive/*`，字段名和含义不变。
- 融合算法没有改动。

## 验证（macOS）

| 项目 | 结果 |
| --- | --- |
| 代码检查 | test-plan 第 1 节的 grep 结果均符合预期 |
| 普通测试 | `./gradlew spotlessApply build` 通过，98 项测试，失败、错误和跳过均为 0 |
| 回放对照 | 用改动前的源日志 `.trae/evidence/localization-ownership/after-source.wpilog` 回放。`FusedPose`（559 个样本）、`AcceptedVision`（559 个）、`OdometryOnly`、`Quality`、`FusionParameters`、`RejectedSamples` 的值和时间戳与源日志逐样本一致；三台相机的 `Vision/<相机>/Decision` 一致 |
| 回放对照（同名字段） | `replay-compare` 比较 70 对输出，68 对一致。`Console` 和 `Scheduler/Events` 有差异，与改动前的回放记录相同 |
| 仿真 | 机器人放在 (2, 2, 0)，由项目外的临时入口运行真实 `Robot` 并注入 DS 状态：禁用 5 秒，遥控使能 10 秒，禁用 2 秒。使能期间的 335 个样本里，`Drive/Quality` 全部为 `VISION`，`Drive/Healthy` 全部为 `true`，`Drive/Request` 全部为 `Idle`。`Drive/FusedPose` 的中位数是 (2.00005, 1.9999)，`Simulation/GroundTruth` 是 (2, 2)，最大偏差 1.7 mm |
| AdvantageScope：布局绑定 | 导入仓库里的 `dashboards/advantagescope/drive.json` 并打开上面的仿真日志。3D 页的位姿绑定显示为 `/RealOutputs/Drive/FusedPose`、`/RealOutputs/Drive/OdometryOnly` 和 `/RealOutputs/Simulation/GroundTruth`。截图保存在 `.trae/evidence/drive-pose-estimator/advantagescope-drive-layout-3d.png` |
| AdvantageScope：3D 画面 | 机器人显示在 `Drive/FusedPose` 处，与 `Simulation/GroundTruth` 重合。截图保存在同目录的 `advantagescope-drive-robot-3d.png` 和近景 `advantagescope-drive-robot-3d-closeup.png`。截图里 Poses 列表的读数是：`/RealOutputs/Drive/FusedPose` 为 (2.000 m, 2.000 m)，`/RealOutputs/Simulation/GroundTruth` 为 (2.000 m, 2.000 m)，`/RealOutputs/Drive/OdometryOnly` 为 (1.998 m, 2.001 m)。时间轴光标在使能时间段内 |

这两张 3D 截图用的是布局的临时副本，不是仓库布局原样。仓库布局没有机器人源，副本在 3D 页加了两个源：绑定 `/RealOutputs/Drive/FusedPose` 的机器人（`type: "robot"`）和显示真值的半透明模型（`type: "ghost"`，绑定 `/RealOutputs/Simulation/GroundTruth`）。仓库文件没有因此改动。截图由子代理操作桌面完成，主助手读图核对了画面内容。

日志和中间结果在 `.trae/evidence/drive-pose-estimator/`：`sim-static.wpilog`、`sim-static-enabled.csv`、`after-source_replayed.wpilog`。

## 未验证

- **仓库布局原样导入时的 3D 画面。** 仓库布局只有四个位姿源，没有机器人源，导入后 3D 画面不显示机器人，提示 “Robot pose not available for camera Orbit Robot”。要显示机器人，需要按 `dashboards/advantagescope/README.md` 的步骤把 `Drive/FusedPose` 手动拖进 3D 场地。自动拖拽没有成功，所以 3D 截图用了加了机器人源的临时副本。
- **`vision.json` 和 `auto.json` 两份布局。** 它们只改了同样的两个键，没有打开验证。
- **预测的三个日志字段。** `PredictedPose`、`PredictionHorizonSeconds`、`PredictionInputAgeSeconds` 没有生产调用方，源日志里不存在，无法做回放对照。
- 由官方 DS 驱动的交互仿真，以及带手柄输入的行驶。
- 实车、Windows 和 Linux。

## 与批准方案的差异

- 分支改名。`refactor/drive-pose-estimator` 改为 `refactor/localization-into-drive`；worktree 目录和 spec 目录的名字没有变。
- 回放和仿真的运行方式。test-plan 写的是用 `./gradlew run`，实际用项目外的临时入口运行同一个 `Robot` 主类，没有占用 Gradle 进程。
- 证据位置。源日志没有复制到任务工作区的 `logs/`，回放在 `/tmp/frc-debug/dp/replay/` 完成，结果复制到 `.trae/evidence/drive-pose-estimator/`。

## 顺带发现（不在本次范围）

本机的 AdvantageScope（`/Applications/AdvantageScope (WPILib).app`）导入布局时提示版本不匹配。3D 页的位姿绑定能恢复，折线图页 “Drive velocity” 的字段绑定没有恢复，显示为空图。折线图页的键本次没有改动。

打开日志后，3D 页的时间轴上没有光标，Poses 列表不显示读数，画面也不渲染。在时间轴上点一下之后才正常显示。

## 合并 fix/auto-trajectory-jerk

按用户要求，`fix/auto-trajectory-jerk` 已合并进本分支，只保留一个分支和一个 worktree。它的 worktree 和分支已删除，提交 `687c503` 保留在合并历史里。

- 提交：位姿估计改动是 `93b3d78`，合并提交是 `8ea592a`。
- 冲突：`Drive.java`、`DriveAssembly.java`、`ARCHITECTURE.md`、`docs/guidance/localization-walkthrough.md`、`subsystems/drive/AGENTS.md`，以及被删除的 `localization/AGENTS.md`。处理方式是保留两边的内容：估计器调用改为 `poseEstimator.reset`，并保留 `io.resetPose(pose)`；文档里关于 reset 搬动仿真模型的说明并入新的位姿估计章节。
- 随合并调整：`DriveIOSimTest` 原来直接创建 `Localization`，改为通过 `Drive` 构造。

合并后的验证（macOS）：

| 项目 | 结果 |
| --- | --- |
| 普通测试 | `./gradlew spotlessApply build` 通过，100 项测试，失败、错误和跳过均为 0 |
| 自动路线 | straight 路线在同一进程里连续运行 3 次，3 次都是 `Auto/Result=SUCCESS`。终点误差 1–4 mm，估计位姿与真值的差不超过 4 mm。第 3 次运行有 2 个样本的 `Drive/Quality` 为 `UNAVAILABLE`，这是已知的仿真里程计启动中断 |
| 回放对照 | 与合并前相同：6 个有数据的字段和三台相机的融合决定与源日志逐样本一致 |

## 交付状态

2026-12-10 按用户要求合入 `main`，没有推送。任务 worktree `.trae/worktrees/drive-pose-estimator` 和分支 `refactor/localization-into-drive` 在合入后清理。
