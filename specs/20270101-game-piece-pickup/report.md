# 训练场近场拾取验收

## #55 复核

基于已合入 #56 的 `d1ed34d`，在 MacBook Air 的干净工作树验证 `e27665a`。按已装镜头分发二维观测，空帧由配置决定。车载挂点保留三维。旧日志不再作为当前输入。[上轮原始记录](https://github.com/yuhao1118/frc-2027/blob/a191f1d3b0817756c4c05ee06ed8bb91991f794b/specs/20270101-game-piece-pickup/report.md)保留云端丢时、触发修正及早期基线对照。

**追球、丢球通过。动态避障完成绕行，交还后的 3 cm 真值停车检查未通过。** macOS 27.3 arm64、Temurin 25.0.4.1、MuJoCo 3.11.0。训练场默认起点、蓝方、种子 6766，关闭视频流。各工作树 `.trae/acceptance/<场景>-<会话>/source.wpilog` 保存原始输入，以下取会话前八位。判读只适配字段名和二维坐标，保留全部行为要求和阈值。

| 模拟驾驶站入口 | 结果 |
| --- | --- |
| `pathfind-cycle` / `pickup` · `4ba6eec9` · 17 s | 搜索入口偏差 12.39 cm。A 横移 18 cm 后，交接时车身真值 (−7.1454, 0.1248)，距新退距点 1.59 cm。停车后完成一次升降，两次均收到本次 ready。 |
| `pathfind-cycle` / `pickup-lost` · `ee2b182b` · 14 s | 搜索入口偏差 10.21 cm。跟踪前进 10.68 cm，1557717.580 s 首帧只剩 B，当拍 `TARGET_LOST`、`TRACK_FAILED`，驱动转为 `Idle` 并保持，最终 0.000 m/s。机构全程 `IDLE`。 |
| [动态避障](../../docs/reference/verification-scenarios.md#动态寻路) `pathfind-auto` / `avoid` · `dfa447be` · 13 s | 15 帧车辆观测，车间最小净距 59.7 cm，静态净距 38.74 cm。交还时融合位置 (−6.9386, 0.0179)，真值 (−6.9670, −0.1054)，距目标 12.95 cm。 |

同一 `avoid` 在未改动的 `d1ed34d`（`c1f4187a`，14 s）同处失败，距目标 12.58 cm。两版交还时质量均为 `SEEDED`，偏差主要在横向，根因未确定。未改导航、定位和验收阈值。

`build :simChecks -PtestTier=required -Pspecial=drive,course,vision,state,pieces,mechanism,world` 用时 100 s，主项目 323 项、仿真核心 53 项、驾驶站 8 项全部通过。定向测试和格式检查共约 53 s，覆盖未装镜头、双路日志恢复、同用途切换空帧策略、30/60 帧估速、换向和多车回退。保留 #56 的三帧速度算法和导航外推。

原生 REPLAY 重算三份当前日志共 7 s。两场追球各 126/127 对、避障 116/117 对输出一致，差异仅为 `Console`，分别有 234、234、245 项未配对。查询脚本从 `Vision/Objects/Cameras` 读出道具镜头 `GAME_PIECE/CLEAR`、车辆镜头 `ROBOT/HOLD`。未验证实车、GUI 或重新运行实拍推理。

## #53 原验收记录

MacBook Air 上，两项 `practice-cycle` 整车验收均通过。移动 A 球后，车停在新退距点附近，电梯完成一次升降。撤去 A 而保留 B 后，车在收到第一帧失配观测时撤销驱动，全程没有机构请求。**两次搜索入口的全场定位偏差分别为 9.27 cm 和 12.34 cm**，练习验证的是进入搜索范围后的相对跟踪。

- 分支 `codex/game-piece-pickup`，基线 [b92e2b8](https://github.com/yuhao1118/frc-2027/commit/b92e2b80614ed6cec9890e1944227de3a07d6b7e) 含 #52。本轮两份整车源日志及同版回放均为 `857b366`，日志元数据确认工作树干净。[前两轮证据](https://github.com/yuhao1118/frc-2027/blob/6674c6c6b34fb1ae9566e366a1b0ce74520854de/specs/20270101-game-piece-pickup/report.md)单列。
- macOS 27.3 arm64、Temurin 25.0.4.1、Gradle 9.4.1、MuJoCo 3.11.0。Air 首轮构建及验收命令累计约 202 秒，含环境预编译 6 秒、首次两场 43 和 17 秒、普通构建 103 秒、修正后两场 14 和 17 秒、回放 3 秒。接口评审后增加 46 秒，合计约 248 秒。按新一轮评审要求另用约 61 秒，其中定向检查 5 秒、旧日志回放 6 秒、首次失败 14 秒、两场整车 17 和 14 秒、同版回放约 5.5 秒。另有日志提取与人工审查时间。云端尝试单列。
- [复现步骤](test-plan.md)使用模拟驾驶站，训练场、蓝方、默认起点、种子 6766，选择已有 Auto，设备预热后启用。两个工况均从 (3.259, 0.0215) 出发。以下坐标以米计，时刻为源日志秒数。

## 整车证据

```sh
unset AKIT_LOG_PATH HALSIM_EXTENSIONS
./gradlew --max-workers=2 simAcceptance -Pworld=practice -Pscenario=pathfind-cycle -Pcondition=pickup -Dfrc.sim.vision.streams=false
./gradlew --max-workers=2 simAcceptance -Pworld=practice -Pscenario=pathfind-cycle -Pcondition=pickup-lost -Dfrc.sim.vision.streams=false
```

[OpMode](../../src/main/java/frc/robot/opmode/auto/PracticeCycleOpMode.java) 用 WPILib Commands v3 的 `fork` 启动保持命令，`waitUntil` 等待到位与升降许可，同时监听跟踪提前结束。丢球也会结束命令，因此不能仅凭命令结束就启动升降。父协程在取消保持前读取到位信号，交接时复核最新目标和停车许可。提前退出或等待超时均不请求机构。底盘只接收位姿来源，不接收升降条件。

### T1 移球与升降 · FR-001 至 FR-006

源会话 `7dc99b56-e9d2-4c13-a534-45f1a0084157`。物理丢时 0，真值最小净距 0.4123 m。

1. `PathfindToPose` 绕障 4.661 s。距原工位 0.0927 m 时已停稳，1468945.191 进入 TRACK。
2. 锁定后 A 从 (−8, −0.04) 移到 (−8, 0.14)。`Assist/FinalPose` 更新 23 次，`Assist/TargetPose` 共 6 个点，Y 从 0.0513 到 0.2218 m。近场模型峰值 0.584 m/s。停车真值 (−7.1454, 0.1255)，距新退距点 (−7.15, 0.14) 0.0152 m，距旧点 0.1656 m。
3. 连续 16 拍约 150 ms 满足对位条件。1468946.490755 交接时融合位置误差 0.0147 m、实测速度 0.0066 m/s。父协程主动取消保持，故 `DirectDriveToPose` 记录 `INTERRUPT` 和 `Assist/Result=CANCELLED`。同拍驱动转为 `Idle`，进入 UPPER 并收到首次 PENDING。
4. 1468947.421 上升到位 1.1009 m，收到 UPPER 就绪并发出下降请求。1468948.271 下降到位 0.2009 m，收到 LOWER 就绪，`PracticeCycle/Result=SUCCESS`。上升和下降各请求一次。

### T2 锁球后丢失 · FR-002 至 FR-006

源会话 `050be12a-309e-4cb5-a036-5df82b1c3337`。物理丢时 0，真值最小净距 0.4130 m。寻路 4.549 s，停车时距工位 0.1234 m。1468964.103 锁定 A 后实际前进约 0.11 m。

| 日志证据 | 最后一次双球曝光 | 撤球后首次曝光 |
| --- | --- | --- |
| `Vision/Frames/RobotDetections` 原始数组 | 相机 3，序号 122，曝光 1468964.323114 | 同一相机，序号 123，曝光 1468964.383189 |
| 类别 0，置信度 0.9 | B 的 yaw 为 −13.580°，A 为 +3.358° | 仅一个框，yaw −15.087°、pitch −19.833° |
| `Simulation/Optics/FuelAtExposure` 真值 | A (−8, −0.04)，B (−7.95, −0.25) | 只剩 B (−7.95, −0.25) |
| `RobotState/GamePieces/fuel` | 两个球心，锁定 A (−7.9749, 0.0789) | 仅 B (−7.9241, −0.1311)，距上一锁定约 0.216 m，超出 0.15 m 关联范围 |

1468964.442694 收到第 123 帧，`Assist/Result`、`PracticeCycle/Result`、`Drive/Request` 同拍变成 `TARGET_LOST`、`TRACK_FAILED`、`Idle`。此后未改追 B，`Superstructure/RequestStatus` 全程为 `IDLE`。当拍模型仍有 0.484 m/s，约 0.21 s 后降至 0.10 m/s 以下，结束时接近零。这里按原始数组长度判读，避免稀疏表格保留旧的第二列。

## 实拍图与模拟相机

**公开权重单图推理。** [2826 Wave Robotics 的 YOLO11n 与 PhotonVision 实拍样本](research.md#3-为什么选-2026-fuel)取自上游 `6b9a99a9`。Linux x86_64 上用 LiteRT 2.5.1 CPU 加载 `fuelV1-yolo11n.tflite`。将 4000×1868 的 `BlueOutpostFuelSpread.jpg` 缩放至 640×299，灰色补边至 640×640，按量化参数解码。置信度 0.50 得到 62 个候选，IoU 0.45 去重后保留 21 框，仍有重叠。人工核对右下球原图框 [3555, 1419, 3770, 1586]，类别 0，置信度 0.9366。单图结果不能推断召回率或独立球数。

- 权重 SHA-256 `bd74b36f230df1e560ce92d0e06b7504dda169462882774fe6154b598a7b9bcb`
- 照片 SHA-256 `fee50b8efaa34c5a443ed7511bae50ebbe566f5afd8f7f48b0bbd46866b8bfe1`

**模拟相机与控制输入。** SIM 给 PhotonCameraSim 提供球形目标和合成置信度，未运行神经网络。实车同形的 [Photon 读端](../../src/main/java/frc/robot/subsystems/vision/photon/VisionIOPhotonVision.java) 记录检测框。[ObjectDetector](../../src/main/java/frc/robot/subsystems/vision/ObjectDetector.java) 查曝光历史，按外参和角度投影。[PracticeCycleOpMode](../../src/main/java/frc/robot/opmode/auto/PracticeCycleOpMode.java) 只从共享状态取球。真值用于生成场景和独立验收。

- T1 相机索引 3，第 119 帧曝光 1468945.091422，A 的 yaw +1.8995°、pitch −17.1562°。曝光附近融合位姿 (−6.93616, 0.02102, 3.13776 rad)，水平镜头前移 0.25 m、高 0.32 m，球心高 0.075 m。按[投影公式](plan.md#2-从检测帧到场地坐标)独立复算得到 (−7.97923, 0.05132)，与发布值、锁定值 (−7.97925, 0.05132) 吻合。车心目标 (−7.12925, 0.05132) 来自这一估计。用真值会得到 (−7.15, −0.04)。
- T2 行驶中第 123 帧，取曝光前最近一条融合日志近似复算 B，距发布值约 1.2 mm。用收到帧时的位姿复算相差约 31 mm。线上代码按曝光时刻插值。两场跟踪中相同曝光时间内球心均未随车移动。

## 回归与回放

- 本轮运行 `simtestClasses` 和 `DriveAssistTest`，12 项通过，覆盖固定对位持续纠偏、动态跟踪到位保持、取消与失配停车。未改 `PathfindToPose`。
- 对两份新源日志分别设置 `AKIT_LOG_PATH`，单独执行 `./gradlew --max-workers=2 run`，按[查询工具](../../scripts/wpilog_query.py)的 `replay-compare` 对照。两场各 131 对中 130 对一致，含 T1 / T2 的 100 / 51 次球组、23 / 6 次锁定、6 / 1 个控制点及全部业务、驾驶输出。仅 Console 有 2/11 条不同，另有 11 条未配对。单边字段各 234 项，含仿真 223、提示 8、Logger 2 和 MapFile 1。两份回放各少禁用后的最后一拍。
- 提交 `a2232f4` 前用已修改的工作树回放 `b21a522` 原始输入，保留原球位作为对照。T1 在原交接时刻 1466046.889437 由父协程结束保持。除 Console 外，配对差异仅有 `Assist/Result` 和调度器两个事件键。`Scheduler/Interruptor` 另有两条未配对记录，分别对应取消保持和清空标记。驾驶和升降请求时序一致。T2 除 Console 外全部配对输出一致。此前 `b21a522` 的 374 项回归和 `15e0019` 的 35 项定向检查见前两轮记录。

## 首次失败和判据修正

- 本轮首次 T1（`a2232f4`，会话 `19e20e8d-9858-4f33-8259-d8d8c5d291a1`）未交接。搜索入口定位偏差 0.1384 m。第 129 帧仍有两球，A 的估计 Y 为 0.3298 m，超过搜索上界 0.3215 m，车按保护逻辑进入 Idle，机构未请求。此场不能证明撤球。将仿真 A 起点 Y 从 0.0215 m 移至 −0.04 m，为横移留出余量。独立断言改为检查实际横移 0.18 m 和相对原点的跟进。邻球、搜索窗、停车标准、控制逻辑均未因本次失败调整。
- 云端三次运行基于 `109c446` 加工作区改动，用时 59、49、33 秒。`ArenaChecks.valid` 首先检出活动期物理丢时增长，分别为 29→40、13→23、10→43 ms，均失败。首次移球提前触发，随后限定穿越方向。第二次观察到六个控制点和一轮升降。第三次没有撤去 A，不能用于判断丢球。云端构建和测试限时中止，结果由 Air 独立核验。
- Air 首轮 `1e941f44` 和 `b707df2a` 在原工位真值 3 cm 断言处失败，实测 9.68 和 8.76 cm。前者最终跟到球附近，后者发现 PATHFIND 的相机工况被替换为 nominal，A 实际仍在移动。已修正 [仿真装配](../../simulation/robots/combat-a/java/combata/CombatASimulation.java)，并要求原始曝光只剩 B。
- 搜索入口的要求是确实停车、看得到球。保留原融合停稳、速度、航向、净空和物理计时检查，按模型真值核对 A 在前方 0.90–1.10 m、横向 ±0.30 m 内。选球时比较相对车体的位置，最终按 A 的实际退距点验车体真值。默认固定工位判据与生产停车逻辑均未改动。原入口的 3 cm 真值精度仍未达到。

## 代码复核与边界

沿[计划](plan.md)从 Auto 读到 [DirectDriveToPose](../../src/main/java/frc/robot/commands/drive/DirectDriveToPose.java) 和上层请求。只复用一个控制循环，更新目标不重启总时限。保留原帧格式与日志键，序号用于审计。地面球在调度前按曝光发布，挂点在调度后按当拍位姿计算。镜头调整查 [VisionConfig](../../src/main/java/frc/robot/subsystems/vision/VisionConfig.java)，业务动作仍由 Auto 决定。模拟工况实际还需经 CombatASimulation 转发。长期说明已同步到架构、坐标、日志和[场景入口](../../docs/reference/verification-scenarios.md)。

默认固定练习和车辆避障按配置走读，未另开整车场次。未操作 GUI、部署或驱动实车。镜头标定、真实推理延迟、相近球交错时的身份连续性及实体拾取仍待实测。此处电梯仅演示业务动作。独立 PR 供共同评审，未合并。
