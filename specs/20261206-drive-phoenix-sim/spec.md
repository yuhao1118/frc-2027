# 底盘 Phoenix 仿真官方化 Full Spec

日期：2026-12-06；Revision：r3；状态：用户于 2026-12-07 已验收 r3 并授权本地合入 main、清理任务 worktree（Git 合入由协调者接下来执行）。
用户确认：r2 于 2026-12-07 批准实施；r3 由用户在 r2 验收 review 中明确指定并授权（Voltage+FOC、恢复基线增益、KrakenX44 分支、注释清理），不是 agent 自评批准；r3 于 2026-12-07 由用户验收通过并授权本地合入 main、清理任务 worktree。
关联 spec：无活跃重叠；历史已完成 spec 不追改。
实施状态：r2 代码与 macOS 标准场景验证已完成（82 tests、straight/arc/cancel/replay 均属 r2 结果）；r3 代码修改与构建/原生仿真验证已完成（BUILD SUCCESSFUL in 10s、82 tests 0 failures 0 errors 0 skipped、原生 FOC 跟踪/增益/视觉测试通过，FR-001/003 原生验证通过），GUI straight/arc/cancel 与新 REPLAY 本轮桌面工具停止未重跑，保留 r2 真实结果与截图并归属 r2；实车/Linux/Windows 未测试，未提交/合并/推送。

## 1. 背景与目标

仿真现在用自建 `PhysicsWorld`（刚体/接触/打滑/电池/故障注入），与真实 Phoenix 控制链完全分离；增益、传动比或 FOC 配错在仿真里发现不了。用户决定：直接用官方 `SimSwerveDrivetrain`，不自己模拟物理世界，这些验证工作放到实车上；同时启用 Pro 高级控制能力。

本次目标：

- SIM 用极薄官方 `SimSwerveDrivetrain` 封装 + 5 ms Notifier 推进唯一官方模型，REAL/SIM 共用 `DriveIOPhoenix` 的设备配置、`ModuleRequest` 和反馈读取。
- 删除 `PhysicsWorld`、`SensorFaults` 及相关物理测试，不保留旧物理旁路或名为 `PhysicsWorld` 的外壳。
- A/B `proLicensed=true`；drive 与 steer 均用 `Voltage+FOC`（EnableFOC 默认 true，有 Pro 许可时在 Voltage+FOC 下运行）。TorqueCurrentFOC 实施难度大、收益不高，本项目不采用。
- timesync 边界：确认原生 DAQ 采样同步适用条件/时间戳（不称控制请求同步）；控制 timesync 缺 native 请求入口与 SystemCore 明确支持证据，列为唯一待确认项，不影响其余工作。
- 视觉仿真适配：去掉物理/故障注入，保留官方相机投影、延迟、NT 读取和三相机/Field2d。

明确不做：不自建刚体/接触/打滑/电池物理模型；不新增后台控制决策线程、第三方补丁或第二份配置；不改 PathPlanner generator 的一次离散化与最终轮力职责；不改 REPLAY 原始输入恢复契约；不手改官方生成结构或 REAL/SIM 分别覆盖配置；本轮不操作真车，不做打滑/轮力/高保真误差矩阵验收。

## 2. 现状与调研（改造前基线）

以下为改造前基线，非当前代码状态：

现状 SIM 数据流：`Drive.runVelocity` → PathPlanner generator → `DriveIOSim`（独立 `implements DriveIO`）→ `PhysicsWorld`（自写 PID/限流/转向速率/接触/电池）。native `SwerveModule` 的增益/ratio/FOC/反馈类型全部不参与。

`DriveIOPhoenix` 持有 native drivetrain，`ModuleRequest` 用 `Velocity`/`Position` + 轮力 FF + `withUpdatePeriod(0)` + `withEnableFOC(proLicensed)`；当前 A/B `proLicensed=false`。这套请求逻辑是 REAL/SIM 应该共用的。

`PhysicsWorld` 提供质量/惯量/接触/打滑/电池/故障/真值历史——本次全部删除。`VisionIOPhotonVisionSim`/`VisionSimProducer`/`VisionAssembly` 直接依赖 `world.pose()`/`world.time()`/`world.samplePose()`/`world.faults()`，删除 `PhysicsWorld` 必须适配。

相关强队、框架一手依据与采纳结论见 [调研](research.md)。

## 3. 拟议方案

改造后 SIM 数据流：

```mermaid
flowchart LR
    N[5 ms Notifier 后台] -->|原生 dt 推进| M[极薄 SimSwerveDrivetrain 封装]
    M -->|只读位姿快照| Q[位姿缓存]
    C[Drive.runVelocity 主周期] --> G[PathPlanner generator]
    G -->|四轮状态+轮力| S[DriveIOSim extends DriveIOPhoenix]
    S -->|共用 ModuleRequest| D[官方 Phoenix 设备]
    M -->|SimState 反馈| D
    D -->|原生反馈批次| S
    Q -->|当前模型位姿| V[官方 VisionSystemSim]
```

核心变化：

- **极薄官方模型封装**：采用 `SimSwerveDrivetrain` 极薄子类/封装，仅提供模型位姿快照与初始场地摆放；电机/传动/摩擦/反馈全部调用官方 `update()`（final），不实现刚体/接触/轮力/打滑动力学。这是位姿适配，不是 `PhysicsWorld` 改名外壳；不在 spec 穷尽积分字段。
- **5 ms Notifier 推进**：采用强队现成 5 ms Notifier 在后台推进官方模型并发布只读位姿快照；主周期只读缓存并记录/定位/调度，后台只运行厂商仿真与快照，不运行机器人控制决策。按原生时间实际 dt 推进，不与主周期重复推进。唯一一个官方模型负责推进，`DriveIOSim extends DriveIOPhoenix` 不再同时调用 `drivetrain.updateSimState` 双重推进。
- **模型位姿快照**：从官方模型输出（`m_modules`/`m_kinem`/`m_lastAngle` 已核实 `protected` 可读）用 WPILib 几何转换记录位姿，仅供相机/场地图。不读 `SwerveDriveState.Pose`（native 估计器产物，受 `resetPose`/`addVisionMeasurement`/传感器配置影响）或 `Localization/FusedPose` 作为视觉源。初始场地摆放属于模型位姿适配的初值，`Localization.resetPose`/native `resetPose` 不移动模型参考位姿，不用 `drivetrain.resetPose` 冒充物理摆放。
- **视觉适配**：官方 `VisionSystemSim` 已保存 1.5 s poseBuffer 并按 `PhotonCameraSim.consumeNextEntryTime`/latency 计算曝光历史（源码已核实），向 `VisionSystemSim.update` 提供当前模型位姿即可，不在 `DriveIOSim` 复制仅为相机服务的 2 s 历史缓冲。`VisionSimProducer` 简化为官方对象适配或合入 `VisionIOPhotonVisionSim`，删除重复 capture/deliver/故障/历史管理；保留标准三相机/NT/Field2d 与读取/融合，`FrameObservation` 契约不变。
- **Pro 与 Voltage+FOC**：A/B `proLicensed=true`。drive 与 steer 均用 `Voltage` 输出 + `EnableFOC(true)`；有 Pro 许可时设备在 Voltage+FOC 下运行。TorqueCurrentFOC 实施难度大、收益不高，本项目不采用。drive 增益恢复基线转子单位实际值（kP=0.15965973333333333、kS=0.2568625、kV=0.12205576154074074、kA=0.008675472213333334）；轮力 FF 仍只由 generator 提供一次。B 仍未标定，输出同为 `Voltage`。
- **配置边界**：SIM 复用 CombatA 的 `TunerConstants6766`；REAL A/B 各自不变。几何/传动/offset 不改。`MotorModels` 按 Pro 选择匹配的官方 FOC 数学参数，保留 A/B 型号，新增 KrakenX44 分支。
- **REPLAY 不变**：空 IO，由 Logger 恢复输入，不创建设备。
- **关闭顺序**：先停止/关闭 sim Notifier，再 `close` native drivetrain（其 `close` 销毁 DAQ），确保设备使用已结束；REPLAY 空 IO 无需关闭。

详细设计见 [实施计划](plan.md)。

## 4. 需求与验收

| ID | 需求 | 可判定的验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | SIM 共用 Phoenix 设备配置、请求和反馈 | `DriveIOSim extends DriveIOPhoenix`；同一 `ModuleRequest` 在 REAL/SIM 下发；`proLicensed=true`、`EnableFOC(true)` | test-plan 代码检查 + 桌面集成 |
| FR-002 | 官方 SimSwerveDrivetrain 推进物理 | 极薄 `SimSwerveDrivetrain` 封装；5 ms Notifier 按原生 dt 推进唯一官方模型；不保留自建物理；不双重推进 | test-plan 桌面 SIM |
| FR-003 | drive Voltage+FOC 输出 | drive 与 steer 均用 `Voltage`+`EnableFOC(true)`；drive 增益恢复基线转子单位实际值（kP=0.15965973333333333、kS=0.2568625、kV=0.12205576154074074、kA=0.008675472213333334） | test-plan 代码检查 + 桌面 SIM |
| FR-004 | 视觉仿真适配 | 删除 `PhysicsWorld` 后视觉仍发布原始帧/Field2d/三相机；读取端契约不变 | test-plan 相机 NT |
| FR-005 | REPLAY 不变 | 原始输入恢复、控制重算路径不变；REPLAY 不创建设备 | test-plan 回放 |
| FR-006 | 标准场景不回归 | straight/arc 到点、禁用停车、取消重运行通过 | test-plan 标准场景 |
| FR-007 | timesync 边界 | 确认原生 DAQ 采样同步适用条件/时间戳（不称控制请求同步）；控制 timesync 未启用（缺 native 请求入口/SystemCore 证据），列为唯一待确认项，不伪造 enabled 开关 | test-plan 代码检查 |

禁用、取消、模式切换边界按 test-plan 执行；真实硬件操作须单独符合用户授权。

## 5. 实施与未决问题

按 [任务清单](tasks.md) 和 [测试计划](test-plan.md) 实施。

未决问题与假设：

- **控制 timesync 唯一待确认项**：控制 timesync 缺 native 请求入口与 SystemCore 明确支持证据（详见 [调研](research.md) §4），本轮不启用、不伪造 enabled 开关；原生 DAQ 采样同步（跨总线 `waitForAll`/`refreshAll`）确认适用条件/时间戳，继续用，不称为控制请求同步。
- **drive 增益**：r3 恢复基线转子单位实际值（kP=0.15965973333333333、kS=0.2568625、kV=0.12205576154074074、kA=0.008675472213333334），不采用 TorqueCurrentFOC。增益单位为转子转/秒（Voltage 输出），gear ratio 由 native `SwerveModule` 处理。实车标定待实车验收。
- **SIM 时序**：5 ms Notifier 按原生时间实际 dt 推进官方模型；主周期只读缓存。不在同一 Java 周期内假定每步同步执行一次 native PID；集成测试检查 sample-major 形状与时间递增。
- **假时钟测试调整**：现有依赖 `PhysicsWorld` 的测试需调整；Phoenix 集成测试用实际原生时间与关闭生命周期。

## 6. 修订与交付

| Revision | 改变了什么 | 文档同步 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版（未 review） | 五份文档 | 未 review |
| r2 | 极薄官方 `SimSwerveDrivetrain` 封装 + 5 ms Notifier，删除自建物理；启用 Pro + A drive `TorqueCurrentFOC`；`SwerveDriveState.Pose` 不作物理真值，视觉去重；timesync 按证据边界处理 | spec、plan、research、tasks、test-plan | r2 已批准（2026-12-07），按当前版本实施 |
| r2 实施收尾 | 代码、测试、文档完成；构建 82 tests 通过；SIM straight/arc + 起点附近取消重跑 + 两次 REPLAY 通过；实施中发现并修复 Phoenix 启动时钟夹取被日志时钟冻结的时间域缺陷（单调时钟夹取） | tasks、test-plan、report | r2 已批准范围内继续，未改目标 |
| r3 | 用户在 r2 验收 review 中明确指定并授权：drive 切回 Voltage+FOC，恢复基线转子单位增益（kP=0.15965973333333333/kS=0.2568625/kV=0.12205576154074074/kA=0.008675472213333334）；MotorModels 加 KrakenX44 分支；通读 diff 清理注释（去防御性/来源叙事）。不采用 TorqueCurrentFOC。r2 的 82 tests/截图/REPLAY 结果属 r2，不写成 r3 已通过；r3 代码与构建/原生仿真验证完成（BUILD SUCCESSFUL in 10s、82 tests 0 failures、FR-001/003 原生验证通过），GUI straight/arc/cancel 与新 REPLAY 本轮桌面工具停止未重跑 | spec、plan、research、tasks、test-plan、report | r3 由用户 r2 review 明确授权，2026-12-07 |

目标、范围、行为、验收或关键方案变化时，先更新并 review 修订版。
验收完成后填写 report，记录最终行为与实际验收结果，不改写已完成历史 spec。
