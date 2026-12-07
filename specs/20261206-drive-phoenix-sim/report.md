# 验收报告：底盘 Phoenix 仿真官方化

**r3 状态（用户于 2026-12-07 已验收 r3 并授权本地合入 main、清理任务 worktree；Git 合入由协调者接下来执行）**

r3 由用户在 r2 验收 review 中明确指定并授权：drive 切回 Voltage+FOC，恢复基线转子单位增益（kP=0.15965973333333333/kS=0.2568625/kV=0.12205576154074074/kA=0.008675472213333334），MotorModels 加 KrakenX44 分支，通读 diff 清理注释。协调者已实际执行验证：`JAVA_HOME=/Users/yuhao1118/.wpilib/2027_alpha7/jdk ./gradlew spotlessApply build` BUILD SUCCESSFUL in 10s（日志 `/Users/yuhao1118/frc-workspace/frc-2027/.trae/glm-drive-review/build-r3.log`）；JUnit XML 合计 82 tests、0 failures、0 errors、0 skipped（本次 compileJava/compileTestJava/test 均执行）。`TunerConstants6766GainsTest` 六条通过（四轮 Voltage 输出、完整基线增益、steer 增益、5.12 极速、A/B proLicensed）；`DriveIOSimTest` 两条原生集成通过（非零摆放保持+resetPose 不移模型、Pro=true+闭环输出 Voltage+实际 ControlMode=VelocityVoltageFOC+sample-major 形状/时间递增+最新采样距单调时钟 <0.05s+1 m/s 四轮目标 0.8–1.2 m/s 跟踪+close 生命周期）；`PhotonPhysicsSimTest`/`VisionSimTest` 通过（三相机 NT 帧、场地图、NT 入口，非视频流播放验收）。协调者全文复核 16 个改动 Java 文件，"未经/迁移/未测/未验证/非实车/review/待验/初值/理论上"扫描无命中，`git diff --check` 通过。本轮桌面操作工具被停止，r3 GUI straight/arc/cancel 与新 REPLAY 未重跑；保留 r2 真实结果与截图并明确归属 r2，不标 r3 全场景通过。实车/Linux/Windows 未测试，未提交/合并/推送。r3 代码与构建/原生仿真验证已完成，交用户验收；GUI 路线仍待后续验收。

第二轮复查发现并已修复：DriveIOSimTest 断言改为真实 FOC 控制模式（VelocityVoltageFOC）而非占位；清理遗留防御性注释（DriveConfig.combatB Javadoc"未测量示例"、MotorModels 文件头"理论上"改客观职责/支持列表）；标定文档不再留旧 TorqueCurrentFOC 模式叙述；r2/r3 结果不再混写，r2 82 tests/截图/REPLAY 归属 r2。

r3 代码修改清单：`TunerConstants6766`（kDriveClosedLoopOutput=Voltage、driveGains 基线值、文件头/driveGains 注释清理）、`MotorModels`（KrakenX44 分支、FOC 注释）、`TunerConstants6766GainsTest`（Voltage 输出 + 基线增益断言）、`DriveIOSimTest`（VelocityVoltageFOC 控制模式断言）、`DriveConfig`（Voltage+FOC 注释）、`DriveIOPhoenix`（captureSample 注释清理）、`DriveIOSim`（updateInputs 注释清理）、`DriveAssembly`（simIO 注释清理）、`VisionSimProducer`（类头/Javadoc 防御性语言清理）。

---

**r2 验收报告（历史，保留正文不改写）**

分支 `refactor/drive-phoenix-sim`；从 main 的 `1e20ebe` 建立 worktree，按已批准的 r2 实施。本轮完成代码、测试与 macOS 桌面验证，等待用户验收；未操作真车，未做 Git 提交/合并/推送。

## 1. 验收结论

> **r2 代码实施与本轮 macOS 标准桌面场景验证完成，待用户验收。** 82 tests 构建通过；straight/arc 到点、起点附近取消重跑、两次原生 REPLAY 均成功。控制 timesync 仍按证据边界列为唯一保留项；实车、Linux/Windows 桌面、CombatB 标定与 control timesync 效果未验证。

关键结果（均有源日志/SDK JSON/截图证据）：

- **构建与单元测试**：`./gradlew spotlessApply build` BUILD SUCCESSFUL，82 tests 全部 PASSED；`DriveIOSimTest` 两条原生测试通过，1 m/s 目标轮速 ±0.2 m/s 断言通过。注释变化后协调者另跑 `spotlessCheck` 通过（`/tmp/frc-drive-implementation/spotless-final-report.log`），该检查不是重跑 82 tests。
- **SIM 标准场景**：straight 目标 (4,2,0) SUCCESS，fused 误差 0.0008 m / 0.002°；arc 目标 (4,3,1) SUCCESS，fused 0.013 m / 0.506°。
- **取消重跑**：起点附近取消 → 0.350 s 内速度降至 0.01 m/s 与 0.01 rad/s 以下 → 重新选 arc 使能 SUCCESS；Scheduler 含 INITIALIZE/INTERRUPT/INITIALIZE/FINISH。
- **原生 REPLAY**：straight 与 cancel+success 两次重放均不创建设备，重算输出同时间对照 0 mismatch；原始输入恢复底盘 623617、视觉 35405、手柄 14 条均 0 mismatch。
- **视觉入口**：三相机 Connected=true，三台 raw/processed CameraPublisher 入口均 connected=true，streams URL 已发布。

## 2. 验证证据

| 场景 | 结果 | 关键数据 | 源日志 / SDK JSON |
| --- | --- | --- | --- |
| 标准构建 | BUILD SUCCESSFUL，82 tests PASSED | `DriveIOSimTest` 2 条通过；1 m/s ±0.2 m/s 断言通过 | `/tmp/frc-drive-implementation/build-r2-verified.log` |
| straight (2,2,0)→(4,2,0) | SUCCESS | fused 0.000824519 m / 0.00195648°；model 0.002408239 m / 0.00430227° | `akit_26-12-07_12-29-42.wpilog` / [`straight-log-summary-final.json`](../../.trae/evidence/drive-phoenix-r2/straight-log-summary-final.json) |
| arc fresh (2,2,0)→(4,3,1) | SUCCESS | fused 0.012998597 m / 0.50640695°；model 0.016423846 m / 0.70379557° | `akit_26-12-07_12-40-47.wpilog` / [`arc-log-summary-final.json`](../../.trae/evidence/drive-phoenix-r2/arc-log-summary-final.json) |
| 起点附近取消 + 重跑 | CANCELLED → SUCCESS | 取消时模型 (2.076, 2.020, 0.106)；0.350313 s 后速度 <0.01；重跑 fused 0.013548749 m / 0.23033929° | `akit_26-12-07_12-45-08.wpilog` / [`cancel-success-summary-final.json`](../../.trae/evidence/drive-phoenix-r2/cancel-success-summary-final.json) |
| REPLAY straight | 0 mismatch | FusedPose 7288/0、TargetPose 235/0、AutoResult 1/0、DriveRequest 3/0 | `_replayed.wpilog` / [`replay-straight-summary.json`](../../.trae/evidence/drive-phoenix-r2/replay-straight-summary.json) |
| REPLAY cancel+success | 0 mismatch | FusedPose 10899/0、OdometryOnly 466/0、AutoResult 2/0、DriveRequest 7/0 | `_replayed.wpilog` / [`replay-cancel-success-summary.json`](../../.trae/evidence/drive-phoenix-r2/replay-cancel-success-summary.json) |
| 三相机 NT 入口 | 入口发布正常 | 三相机 Connected=true；raw/processed 入口 connected=true；帧 8845/8845/8846 | [`arc-nt-final.json`](../../.trae/evidence/drive-phoenix-r2/arc-nt-final.json) / `/tmp/frc-drive-implementation/arc-nt-final.log` |

straight 同源日志的模型、融合位姿与目标均接近 (4,2,0)，具体误差见上表：

![straight 完成场地图](../../.trae/evidence/drive-phoenix-r2/straight-field-native.jpg)

arc 完成时模型与融合位姿达到目标附近，原生截图同时显示三份位置与朝向：

![arc 完成场地图](../../.trae/evidence/drive-phoenix-r2/arc-completion-native.jpg)

REPLAY 同一 `_replayed` 日志两份 x 位姿曲线重叠（值 3.999181 m），两份 SUCCESS 与 Idle 一致。原始输入恢复（[`replay-cancel-success-summary.json`](../../.trae/evidence/drive-phoenix-r2/replay-cancel-success-summary.json) `restored_inputs`）：底盘 `/Drive/State/` 623617 条、视觉 `/Vision/Frames/` 35405 条、手柄 `/Driver/` 14 条，均 0 mismatch。

![REPLAY 位姿与结果对照](../../.trae/evidence/drive-phoenix-r2/replay-position-and-result.jpg)

### 2.1 原生批次与频率

straight 全源批次 0 形状错误、严格递增、有效率 1、实测 244.3486 Hz（设置 250 Hz）。arc 与 cancel 源日志在停进程时最后一周期写入不完整：arc 最后时间 2682970.308898 有 2 个数组形状差异，cancel 最后时间 2683677.033627 有 1 个差异，全部恰好是最后 timestamp。

SDK [`arc-tail-shapes.json`](../../.trae/evidence/drive-phoenix-r2/arc-tail-shapes.json) / [`cancel-stop-final.json`](../../.trae/evidence/drive-phoenix-r2/cancel-stop-final.json) 完整保留原始异常并单独统计排除这一最后 timestamp 后的 `complete_cycle_batch`：arc 完整周期 0 错误、严格递增、有效率 1、233.133 Hz；cancel 完整周期 0 错误、241.477 Hz。全源原始日志形状不是 0 错误；不修改源日志、不掩盖最后周期的统计口径。

### 2.2 视频流播放未验证

三相机 NT 入口发布正常，但测试运行时桌面曾出现 1181–1186 端口占用（见 SIM 运行日志 [`sim-arc-final-r2.log`](file:///tmp/frc-drive-implementation/sim-arc-final-r2.log) 第 82–91 行 `CS: ERROR: bind() to port 118X failed: Address already in use`；[`sim-cancel-early-r2.log`](file:///tmp/frc-drive-implementation/sim-cancel-early-r2.log) 同）。入口发布通过；视频流实际播放未验证、不写成通过。官方 `VisionSystemSim` 的 `cameras` 字段只列"本轮 `consumeNextEntryTime` 已曝光的相机"，截图 1 或 2 台而非固定 3 台，源码 `VisionSystemSim.java` 418–450 可证，非装配遗漏。

![视觉 Sim Field](../../.trae/evidence/drive-phoenix-r2/vision-field-native.jpg)

官方实时模型/三相机 TagPoses 绑定及真实识别线。

![相机曝光与 32 tags 场地图](../../.trae/evidence/drive-phoenix-r2/vision-cameras-and-tags.jpg)

官方 camera 曝光位姿与 32 tags 真实场地图。

## 3. 实施摘要

| 需求 | 实施结果 | 验证状态 |
| --- | --- | --- |
| FR-001 SIM 共用 Phoenix | `DriveIOSim extends DriveIOPhoenix`；同一 `ModuleRequest`；`proLicensed=true`、`EnableFOC(true)` | 通过（代码检查 + 集成） |
| FR-002 官方推进 | 极薄 `SimSwerveDrivetrain` 子类 + 5 ms Notifier 推进唯一官方模型；`PhysicsWorld`/`SensorFaults` 已删除 | 通过（桌面 SIM） |
| FR-003 A 力矩控制 | A `kDriveClosedLoopOutput=TorqueCurrentFOC`，drive gains KP=10/KS=1.5/KV=0（A 单位）；steer `Voltage`；`MotorModels` FOC 参数 | 通过（代码检查 + 桌面 1 m/s 跟踪） |
| FR-004 视觉适配 | `VisionSimProducer` 为 `VisionSystemSim.update(pose)` 极薄适配；删除历史复刻与故障注入；`FrameObservation` 契约不变 | 通过（相机 NT 入口） |
| FR-005 REPLAY 不变 | REPLAY 空 IO，原生重放不创建设备，控制重算 0 mismatch | 通过（两次 REPLAY） |
| FR-006 标准场景不回归 | straight/arc 到点、起点附近取消重跑通过 | 通过 |
| FR-007 timesync 边界 | 控制时序同步未启用（`ControlTimesyncFreqHz=0`），无伪造 enabled；原生 DAQ 入口与时间戳已验证（250 Hz 配置、桌面 233–244 Hz、sample-major 形状/严格递增），不称控制请求同步 | 保留项（见 §5） |

## 4. 已修复的时间域缺陷

> 在 r2 已批准范围内发现并修复 Phoenix 启动时钟夹取缺陷，未改变目标或方案。

`DriveIOPhoenix` 构造器原本用 `Timer.getTimestamp()` 夹取 Phoenix 信号时钟偏移。`Logger.start()` 会把 `Timer.getTimestamp()` 重定向到日志时钟，构造期间该时钟只在周期入口更新，夹取窗口会被冻结时间压扁，导致 `clockOffset` 偏大、采样时间戳偏移。

修复：改用 `Timer.getMonotonicTimestamp()` 在构造器中夹取（`before` 与 `after` 两次单调时钟取中值减 Phoenix `Utils.getCurrentTimeSeconds()`）。单调时钟不受日志时钟重定向影响。`DriveIOSimTest` 断言最新 sample 时间戳与单调时钟相差 <0.05 s 通过。控制仍共用注入时钟，SIM 5 ms Notifier 用 `Timer.getMonotonicTimestamp()` 计算实际 dt。

## 5. 未验证项与已知限制

### 5.1 未验证项

- **实车**：CAN、固件、精度、A drive `TorqueCurrentFOC` 实车增益标定——SIM 桌面观察速度跟踪，实车标定待实车验收。
- **Linux/Windows 桌面**：本轮仅在 macOS 验证。
- **CombatB 标定**：仍是未标定示例，B drive/steer 均 `Voltage`，不扩大验收。
- **control timesync 效果**：缺 native `ModuleRequest` 的 `UseTimesync` 入口与 SystemCore 明确支持证据（见 [research](research.md) §4），本轮不启用、不伪造 enabled，列为唯一待确认项，无效果可验。原生 DAQ 采样入口与时间戳已桌面验证（250 Hz 配置、233–244 Hz 实测、sample-major 形状/严格递增）；官方 SystemCore 跨总线 `waitForAll`/`refreshAll` 支持见 [research](research.md) §4，非本轮实车实测，不称桌面已证明实机跨总线采样同步效果。

### 5.2 已知限制：偏离起点后直接重跑不保证成功

标准测试计划限定起点附近取消重跑，该场景已通过。较晚取消的首次尝试（`akit_26-12-07_12-42-30.wpilog`，已从起点走到约 (2.37, 2.08, 0.29)）后直接重跑返回 TIMEOUT，[`cancel-restart-live.json`](../../.trae/evidence/drive-phoenix-r2/cancel-restart-live.json) 记录该结果。

`Drive.resetPose` 只重置 Localization 位姿，不移动模型参考位姿。本轮未改变自动策略，偏离起点后直接重跑仍不保证成功。

## 6. 修订与交付

代码实现见 §3 实施摘要与 [tasks.md](tasks.md) 阶段 1–4，目标和范围沿用已批准的 r2。实施中补充修复了 §4 的时间域缺陷。收尾记录阶段同步 spec、注释与 [test-plan.md](test-plan.md) 实际结果；注释变化后的 `spotlessCheck` 已通过。

| 项 | 内容 |
| --- | --- |
| 证据目录 | `.trae/evidence/drive-phoenix-r2/`（SDK JSON + 原生截图）；`.trae/logs/drive-phoenix-r2/`（源日志 + 重放日志）；`/tmp/frc-drive-implementation/`（构建与 REPLAY stdout/stderr） |
| r2 状态 | awaiting_user_acceptance（待用户验收） |
| r3 状态 | 代码与构建/原生仿真验证完成，交用户验收；GUI straight/arc/cancel 与新 REPLAY 待后续验收；日志 `/Users/yuhao1118/frc-workspace/frc-2027/.trae/glm-drive-review/build-r3.log` |

下一步：r3 代码与构建/原生仿真验证已完成，交用户验收；GUI straight/arc/cancel 与新 REPLAY 待后续验收；实车标定与 control timesync 待后续授权任务。
