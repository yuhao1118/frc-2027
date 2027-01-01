# 训练场近场拾取验收

MacBook Air 上，两项 `practice-cycle` 整车验收均通过。移动 A 球后，车停在新退距点附近，电梯完成一次升降。撤去 A 而保留 B 后，车在收到第一帧失配观测时撤销驱动，全程没有机构请求。**远程导航仍有约 10–12 cm 全场定位偏差**，练习验证的是进入搜索范围后的相对跟踪。

- 分支 `codex/game-piece-pickup`，基线 [b92e2b8](https://github.com/yuhao1118/frc-2027/commit/b92e2b80614ed6cec9890e1944227de3a07d6b7e) 含 #52。两份通过的整车源日志和首次同版回放均为 `b21a522`。评审后的代码 `15e0019` 复用这两份源日志重算。各次运行工作树均已提交。
- macOS 27.3 arm64、Temurin 25.0.4.1、Gradle 9.4.1、MuJoCo 3.11.0。Air 首轮构建及验收命令累计约 202 秒，含环境预编译 6 秒、首次两场 43 和 17 秒、普通构建 103 秒、修正后两场 14 和 17 秒、回放 3 秒。接口评审后增加 46 秒，合计约 248 秒。另有日志提取与人工审查时间。云端尝试单列。
- [复现步骤](test-plan.md)使用模拟驾驶站，训练场、蓝方、默认起点、种子 6766，选择已有 Auto，设备预热后启用。两个工况均从 (3.259, 0.0215) 出发。以下坐标以米计，时刻为源日志秒数。

## 整车证据

```sh
unset AKIT_LOG_PATH HALSIM_EXTENSIONS
./gradlew --max-workers=2 simAcceptance -Pworld=practice -Pscenario=pathfind-cycle -Pcondition=pickup -Dfrc.sim.vision.streams=false
./gradlew --max-workers=2 simAcceptance -Pworld=practice -Pscenario=pathfind-cycle -Pcondition=pickup-lost -Dfrc.sim.vision.streams=false
```

### T1 移球与升降 · FR-001 至 FR-006

源会话 `f0a427ed-d922-493d-898e-ca2d5f09c208`。物理丢时 0，真值最小净距 0.4133 m。

1. `PathfindToPose` 从 1466041.078 起绕障，用时 4.511 s。原工位停车许可满足后进入 TRACK。交接时车体真值距工位 0.1224 m，A 在搜索窗内。
2. A 在锁定后从 (−8, 0.0215) 移到 (−8, 0.2015)。`Assist/FinalPose` 更新 22 次，`Assist/TargetPose` 共 6 个点，Y 从 0.1391 到 0.3013 m。近场模型峰值 0.587 m/s。停车真值 (−7.1454, 0.1784)，距新退距点 (−7.15, 0.2015) 0.0235 m，距旧点 0.1570 m。
3. 到位前连续 17 拍、约 160 ms 满足原对位判据。1466046.889 交接时融合位置误差 0.0240 m、实测速度 0.0015 m/s。上升到 1.1009 m 后于 1466047.819 收到 UPPER 就绪，再下降至 0.2009 m，1466048.680 收到 LOWER 就绪并成功退出。两次请求各一次。

### T2 锁球后丢失 · FR-002 至 FR-006

源会话 `a122ad4c-6d04-4d4e-9342-8949f0742e27`。物理丢时 0，真值最小净距 0.4062 m。寻路 4.660 s，交接时距工位 0.1002 m。1466027.336 锁定 A 后实际前进约 0.12 m。

| 日志证据 | 最后一次双球曝光 | 撤球后首次曝光 |
| --- | --- | --- |
| `Vision/Frames/RobotDetections` 原始数组 | 相机 3，序号 124，曝光 1466027.557323 | 同一相机，序号 125，曝光 1466027.617742 |
| 类别 0，置信度 0.9 | B 的 yaw 为 −15.923°，A 为 +5.644° | 仅一个框，yaw −17.846°、pitch −19.372° |
| `Simulation/Optics/FuelAtExposure` 真值 | A (−8, 0.0215)，B (−7.95, −0.25) | 只剩 B (−7.95, −0.25) |
| `RobotState/GamePieces/fuel` | 两个球心，锁定 A (−7.9802, 0.1198) | 仅 B (−7.9297, −0.1516)，距上一锁定约 0.276 m，超出 0.15 m 关联范围 |

1466027.677250 收到第 125 帧，`Assist/Result`、`PracticeCycle/Result`、`Drive/Request` 同拍变成 `TARGET_LOST`、`TRACK_FAILED`、`Idle`。此后未改追 B，`Superstructure/RequestStatus` 全程为 `IDLE`。当拍模型仍有 0.545 m/s，约 0.21 s 后降至 0.10 m/s 以下，结束时接近零。这里按原始数组长度判读，避免稀疏表格保留旧的第二列。

## 实拍图与模拟相机

**公开权重单图推理。** [2826 Wave Robotics 的 YOLO11n 与 PhotonVision 实拍样本](research.md#3-为什么选-2026-fuel)取自上游 `6b9a99a9`。Linux x86_64 上用 LiteRT 2.5.1 CPU 加载 `fuelV1-yolo11n.tflite`。将 4000×1868 的 `BlueOutpostFuelSpread.jpg` 缩放至 640×299，灰色补边至 640×640，按量化参数解码。置信度 0.50 得到 62 个候选，IoU 0.45 去重后保留 21 框，仍有重叠。人工核对右下球原图框 [3555, 1419, 3770, 1586]，类别 0，置信度 0.9366。单图结果不能推断召回率或独立球数。

- 权重 SHA-256 `bd74b36f230df1e560ce92d0e06b7504dda169462882774fe6154b598a7b9bcb`
- 照片 SHA-256 `fee50b8efaa34c5a443ed7511bae50ebbe566f5afd8f7f48b0bbd46866b8bfe1`

**模拟相机与控制输入。** SIM 给 PhotonCameraSim 提供球形目标和合成置信度，未运行神经网络。实车同形的 [Photon 读端](../../src/main/java/frc/robot/subsystems/vision/photon/VisionIOPhotonVision.java) 记录检测框。[ObjectDetector](../../src/main/java/frc/robot/subsystems/vision/ObjectDetector.java) 查曝光历史，按外参和角度投影。[PracticeCycleOpMode](../../src/main/java/frc/robot/opmode/auto/PracticeCycleOpMode.java) 只从共享状态取球。真值用于生成场景和独立验收。

- T1 的 `fuel-front` 是第 4 台相机，索引 3。第 117 帧曝光 1466045.529701，A 的 yaw +8.5023°、pitch −17.1121°。曝光附近融合位姿 (−6.93781, 0.01826, 3.13848 rad)，水平镜头前移 0.25 m、高 0.32 m，球心高 0.075 m。按[投影公式](plan.md#2-从检测帧到场地坐标)独立复算得到 (−7.97448, 0.13914)，与发布值、锁定值吻合。车心目标 (−7.12448, 0.13914) 用的是这个估计值。直接取真值会得到 (−7.15, 0.0215)。
- T2 行驶中第 125 帧，取曝光前最近一条融合日志近似复算 B，距实际发布值约 4 mm。用到帧时的位姿复算相差约 31 mm。线上代码按曝光时刻插值。T1 跟踪期间，相同曝光时间内球心没有随车移动。车辆障碍保持空组。

## 回归与回放

- `./gradlew --max-workers=2 :spotlessJavaApply build :simChecks -PtestTier=required -Pspecial=drive,course,vision,state,pieces,mechanism,world --continue` 通过。普通测试 313、物理库 53、驾驶站输入 8，共 374 项，零跳过。覆盖两台类别 0 镜头独立分流、车载挂点随车、地面组保持与清空、命令复用和定点保持。
- 以 T1 的 `source.wpilog` 设置 `AKIT_LOG_PATH` 后单独执行 `./gradlew --max-workers=2 run`，按[查询工具](../../scripts/wpilog_query.py)的 `replay-compare` 对照。131 对中 130 对一致，含 98 次球组、193 次曝光时间、22 次锁定、6 个实际目标、驾驶和业务输出。仅 Console 有 2/11 条不同，另有 11 条未配对。单边字段 234 项，含仿真 223、提示 8、Logger 2 和 MapFile 1。回放 1148 拍，源日志 1149 拍，尾部少约 9.8 ms，位于禁用后。

### 评审后的两份源日志回归

`15e0019` 将地面观测改为 `GamePieceState.GroundObservation`。相机有一个可选的 `ObjectDetection`，由用途和标定组成，保持原五项 `Detection` 的日志布局。由训练场配置提供 `fuel` 分组和原相机日志键。直接对位从 `Supplier<Optional<Pose2d>>` 取场地目标，`track` 选择动态来源，`withFinishAtGoal` 独立配置业务许可。默认到位继续保持。本次未改 `PathfindToPose`。

- 将两份原始日志分别复制到独立目录，核对 SHA-256，再按上述 REPLAY 入口重算，合计约 6 秒。两次都是 131 对中仅 Console 有差异，均有 234 项单边字段。T1 的 98 条道具组、22 次锁定更新、6 个控制点和两次升降请求完整配对。T2 的 54 条道具组、唯一控制点、失配停车以及机构空闲与原日志一致。两份回放各少禁用后末拍。没有重新运行物理场景。
- 定向检查先用 19 秒验证 34 项。最终 `spotlessJavaCheck`、`simtestClasses`、35 项回归用时约 21 秒。覆盖 `DriveAssistTest`、`ObjectDetectorTest`、`GamePieceStateTest`、`MixedVisionTest`、`VisionTagInputsTest`。原 PR 的 CI 在 `DriveIOSimTest.asynchronousSupplyProfilesPreserveSlipCurrentAndSteering` 未同时取得限流回执与里程计。将它纳入末次定向检查，Air 通过。未更改该测试、限流或物理逻辑。

## 首次失败和判据修正

- 云端三次运行基于 `109c446` 加工作区改动，用时 59、49、33 秒。`ArenaChecks.valid` 首先检出活动期物理丢时增长，分别为 29→40、13→23、10→43 ms，均失败。首次移球提前触发，随后限定穿越方向。第二次观察到六个控制点和一轮升降。第三次没有撤去 A，不能用于判断丢球。云端构建和测试限时中止，结果由 Air 独立核验。
- Air 首轮 `1e941f44` 和 `b707df2a` 在原工位真值 3 cm 断言处失败，实测 9.68 和 8.76 cm。前者最终跟到球附近，后者发现 PATHFIND 的相机工况被替换为 nominal，A 实际仍在移动。已修正 [仿真装配](../../simulation/robots/combat-a/java/combata/CombatASimulation.java)，并要求原始曝光只剩 B。
- 搜索入口的要求是确实停车、看得到球。保留原融合停稳、速度、航向、净空和物理计时检查，按模型真值核对 A 在前方 0.90–1.10 m、横向 ±0.30 m 内。选球时比较相对车体的位置，最终按 A 的实际退距点验车体真值。默认固定工位判据与生产停车逻辑均未改动。原入口的 3 cm 真值精度仍未达到。

## 代码复核与边界

沿[计划](plan.md)从 Auto 读到 [DirectDriveToPose](../../src/main/java/frc/robot/commands/drive/DirectDriveToPose.java) 和上层请求。只复用一个控制循环，更新目标不重启总时限。保留原帧格式与日志键，序号用于审计。地面球在调度前按曝光发布，挂点在调度后按当拍位姿计算。镜头调整查 [VisionConfig](../../src/main/java/frc/robot/subsystems/vision/VisionConfig.java)，业务动作仍由 Auto 决定。模拟工况实际还需经 CombatASimulation 转发。长期说明已同步到架构、坐标、日志和[场景入口](../../docs/reference/verification-scenarios.md)。

默认固定练习和车辆避障按配置走读，未另开整车场次。未操作 GUI、部署或驱动实车。镜头标定、真实推理延迟、相近球交错时的身份连续性及实体拾取仍待实测。此处电梯仅演示业务动作。独立 PR 供共同评审，未合并。
