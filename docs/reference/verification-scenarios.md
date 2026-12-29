# 仿真验证场景

用相同机器人程序、驾驶站和手柄输入测试。Phoenix 模拟设备的控制与限流，MuJoCo 计算车身和车轮的实际运动。控制只读设备。整车检查再从当次日志比较指令、读数和实际运动。

从当前任务工作区运行命令。Windows PowerShell 把 `./gradlew` 换成 `.\gradlew.bat`。各场景按要验证的动作摆车。

## 物理训练场

用 `./gradlew simAcceptance -Pscenario=arena-contact` 检查顶墙和退离。完整场景名以 `simScenarios` 为准。默认蓝方。训练专项按场景选择摆位（可用 `-Dfrc.sim.pose=x,y,yawDegrees` 明确覆盖）。设备每 5 ms 更新，物理每 1 ms 推进。活动期间丢时或事件溢出判无效。整车检查用接触记录、真值和计时判定结果，机器人控制只读传感器和驾驶站输入。

| 场景 | 要回答的问题 |
| --- | --- |
| arena-grip | 对照名义轮胎、低抓地、磨损和重车的转舵、起步、刹停与轮程。驾驶断连与接管另跑 teleop 和 pathfind-cancel |
| arena-contact、arena-field | 顶住中央障碍能否退开，车能否通过红方窄门并撞到末柱 |
| arena-optics | 原装、左前实装横移 20 mm、单镜头遮挡、延迟抖动下，三台镜头是否分别拍摄和交付，哪些帧被接纳 |
| arena-vision | 同一段手动进退与停车，比较三种相机安装条件下的定位误差和精定位许可 |
| arena-passage | 在 2024 穿过 Stage 支柱，在 2025 从 Barge 中心支撑南边穿过，在 2026 沿南侧 Trench 通过 |
| arena-power | 同时加速升梯或延迟升梯，记录三米线、电梯上位、压降、恢复与限流实际确认 |
| arena-power-cycle | 手动加速中禁用，停稳后重新启动、加速。按周期复算支路与全车电量，核待机与连续耗电。另加 `-Dfrc.sim.pose=2,1.2,0` 复跑 |
| arena-ramp | [比较快慢与方向](#冲坡回中和托底)，验证真腾空、空中撤销动力、不同梁高的受阻情况和两条北绕线 |
| arena-north | 从北柱外侧无碰撞通过，四轮在三个截面的抓地上限与本车平地值相同 |
| arena-tour | 同一局能否从蓝方桩区开到红方再回来 |
| arena-endurance | 单车连续行驶 60 s。查求解耗时、主循环、队列和丢时 |

### 换轮胎与梁高

在桌面端给一局指定车况。只改本车，地图、碰撞测试车和程序里的标称轮径、控制增益不变。每次重启重新取值。

| 可选参数 | 含义与范围 |
| --- | --- |
| `-PwheelGrip=0.8` | 全场抓地上限乘 0.8。倍率大于 0 且不超过 1，默认 1 |
| `-PwheelWearMm=1` | 轮子**半径**减少 1 mm，允许 0–5 mm，默认 0。量到直径少了 2 mm 就填 1 |
| `-PframeClearanceMm=69.85` | 仅综合训练场。新轮平地时梁底的离地高度，默认 100 mm。必须大于磨损量。仅改变四梁下沿，轮轴与模组底板跟随车身，可做[托底对照](#冲坡回中和托底) |

```sh
./gradlew run -PsimInput=gui -PwheelWearMm=1 -PwheelGrip=0.8
./gradlew simAcceptance -Pscenario=arena-grip -PwheelGrip=0.8
./gradlew simAcceptance -Pscenario=arena-grip -PwheelWearMm=1
```

两项轮胎参数可分别或同时用于训练世界，包括历年地图。只给参数不接驾驶站时没有指令输入。回放不创建仿真设备。低抓地用 `-PwheelGrip=0.5`，磨损 2% 用 `-PwheelWearMm=1.016`。`-Pcondition=heavy` 用于重车对照，`weak` 用于电池工况。用相同档位、初态和输入配对，先看实际抓地上限、滑速、转过的圈数和停车距离，再看纯里程与融合位置分别差多少。

磨损测试分别检查从起步到停下的编码距离与轮程，以及低滑速段的轮程与车身实移。后一项只累计相邻两帧车速均不低于 2 m/s、四轮滑速绝对值均不超过 0.01 m/s 的区间。全程的制动距离与最大轮程差仍含打滑。

### 冲坡、回中和托底

坡就在[练习场](../../simulation/fields/practice/README.md)北边。开 [SimGUI 或 DS](../guidance/acceptance.md#人辅助验收) 后从 (8.50, 7.15) 朝东可直接驶上去，走 y=5.80 可绕开。启动时车角不能压坡。无需开启某个考题。用 [AdvantageScope 视图](../../dashboards/advantagescope/README.md) 分别看展示车、底部承重、轮速和真值变化。

```bash
./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=fast
./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=push -Dfrc.sim.seed=6766
./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=clearance -PframeClearanceMm=44.45
./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=over -Dfrc.sim.seed=6766
./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=around -Dfrc.sim.seed=6766
```

| `-Pcondition` | 怎么开、怎么看 |
| --- | --- |
| `slow`（默认）、`reverse`、`edge` | 慢速正向、倒车、左轮压坡。看第一只承重轮、俯仰和侧倾，要求过坡后回平停稳。倒车从东侧起步，不移动镜头 |
| `fast` | 全推且按住右肩慢速键，到程序估计 x>10.60 m 时松开慢速键。继续全推至估计 x>13.20 m 后回中。至少一次完整腾空 20 ms，落地后回平停稳。超过模型范围的试次作废 |
| `brake`、`disable` | 同样助跑，松慢速键后约 0.245 s 回中或停用。验实际变化是否落在空中、车身是否继续按惯性和重力运动。停用组落地后再启动 |
| `push` | 本车从 (10, 7.15) 出发，以 0.42 推杆接近坡脚 1.56 s，换 0.92 推杆 0.85 s，再回中。后车从 (7.5, 7.15) 追撞。看两车分离后，四轮失去支撑时轮速、编码器与质心的变化，再量定位误差和恢复时间 |
| `clearance` | 推杆 0.415 持续 9.20 s，回中 0.75 s，倒退 1.05 s。对照 44.45、69.85、100 mm。验收成功表示完成测量，是否托底、通过和脱困分别看日志。保持相同轮胎、电池、种子和驾驶输入 |
| `over`、`around` | 从 (5,4) 绕中央障碍北侧，分别过坡或从南侧平路绕坡，绕末柱进绿框。按 `Simulation/GroundTruth` 比较实际走线与停车位置 |

停车前后都要看位置。若停用时相机用多标签建立了新的场地基准，日志会出现 `InitialMultiTagSeed`。验收从这里重新计算相对里程，始终按同一场地坐标检查绝对融合误差。

判断离地要把轮子和车底一起看。四轮和车底净距都大于 1 mm、无承重或碰撞并连续 20 ms 才算完整腾空。持续要求前进、动力正常、无外部阻挡时，半秒内车心任两点相距不超过 50 mm，且坡面或脊顶支撑车底平均达到车重的 30%，判持续托底。它与最后能否滑过去可以同时成立。详见[过坡验收](../../specs/20261221-frc-simulation/test-plan.md#直坡与托底)。

### 固定侧撞

```sh
./gradlew simAcceptance -Pscenario=arena-contact -Pcondition=still
./gradlew simAcceptance -Pscenario=arena-contact -Pcondition=side
```

- 静止和侧撞都先在禁用时建立视觉历史再启动。侧撞车从 (6.2,1.6) 固定等 1.5 s 避开电梯复位电流，再向北加速 1.1 s，随后制动。观察碰前两车各自的电流、横移、轮程和碰后融合误差。没有 `-Pcondition` 时仍为原来顶中央障碍后退的测试。
- 在训练布局中看测试车和本车是否接触。对照 `Simulation/ImpactCar/ElapsedSeconds`、`Request` 与 `Simulation/Arena/ContactPair`，区分开始驱动和真正撞上的时刻。

### 历年场地

默认车型在历年场地支持手动驾驶、`arena-field`、`arena-passage`、自动菜单、单点、Back 和三桩。`arena-passage` 需要选择 2024、2025 或 2026。其余整车场景沿用各自的场地限制。SubZero 只使用下列 2025 专项或手动驾驶。

```sh
./gradlew simAcceptance -Pscenario=arena-field -Pworld=2025
./gradlew simAcceptance -Pscenario=arena-passage -Pworld=2025
```

把年份换成 2024 或 2026 即可重跑。第一条要求车撞到图纸上的固定实体，最大前进位置距手算车心 ≤25 mm，并能退离。第二条从开口前向 +X 直行，要求越过远侧截面、全程不碰、松杆后停稳。两条都核对当年的原生标签和内框。换年度不重用训练路线。具体尺寸和近似见[地面结构](../../specs/20261221-frc-simulation/research.md#历年地面结构如何复核)。

### SubZero 2025

默认车型是 `combat-a`。只选 2025 不会改变机构和相机。以下场景每次运行一个，均须显式指定车型与场地。

```sh
./gradlew simAcceptance -Pworld=2025 -PsimRobot=subzero-2025 -Pscenario=subzero-load
```

| 更换 `-Pscenario` 的值 | 检查重点 |
| --- | --- |
| `subzero-load` | 带偏置回零，交接、升梯同时加速、L4 制动。记录逐步间隙、法向冲量和姿态，核对载荷与相机曝光 |
| `subzero-handoff` | 蓝红两段遥控，提前取消、松开 RT 后继续交接、锁侧、得分、断连与模式切换 |
| `subzero-vision` | 实际左右混接四机随车平移旋转，核对逐相机解、融合、确认和误差。左右换侧与单厂商基线由 `MixedVisionTest` 覆盖 |
| `subzero-endurance` | 单车四机和机构运行 60 s，核对物理进度、电池、批耗时、丢时和溢出 |
| `subzero-impact` | 首段真实侧撞，继续驾驶和机构动作，双车共 60 s。两段长测的运行超时均为 120 s |

看[手柄和四个视图](../../dashboards/advantagescope/README.md#subzero-2025)。停止 SIM 后，`AKIT_LOG_PATH="/绝对路径/source.wpilog" ./gradlew run` 复算控制。车型和场地从源日志恢复。不要把原始物理轮载当作回放输出。

### 动态寻路

练习场与年度场地使用相同的场景名。实车包和 SIM 都读取[场地选择](../../src/main/deploy/README.md#动态寻路和地图)。`-Pworld` 会覆盖同一次构建的选择。下面命令只启动桌面仿真。

| 场景 | 默认摆位与目标 | 判读重点 |
| --- | --- | --- |
| `pathfind-menu` | 禁用时切换选项，断站重连 | 全部场地都有单点和三桩两个 Auto。另有 12 项 Utility 和 1 项 Teleop。核对无效 ID、预览清空和重选 |
| `pathfind-auto`、`pathfind-teleop` | 练习场从 (5,4) 出发，年度从 (2.25,4.05) 出发。终点固定为 (15.2,4,0°)。2026 终点禁行，两入口均在首次搜索前退出停车 | 蓝方等待 `RobotState/Pose/Precise`。在 Auto 选 `practice-pathfind`，或在手动驾驶中停稳并按住 Back。对照[同一组日志](logging.md#动态寻路) |
| `pathfind-three-post`、`restart` | 从练习场放线框 (1.20,4,0°) 接入，按顺序通过 15 门，在第 16 门停稳 | 真值航向累计六圈，误差 ≤ 1.5°。重启在第 8 门中断、手动归位再走，核对[取消当拍与第二次启动](../../src/simtest/java/frc/robot/course/PathfindChecks.java) |
| `pathfind-three-post -Pworld=2025` 等年度场景 | 从通行格 (2.25,4.05,0°) 选三桩，预览 16 门，精定位后尝试启动 | 从原图和编辑点独立核对禁行门。2024 为 1、4、5、9、12、13，2025 和 2026 为 4、5、12、13。任务退出，零搜索、零速度请求、零接触 |
| `pathfind-blind` | 柱前 (9.8,4,0°) | 全场 14 张标签。首段里程计健康、地图可用但定位未确认，拒绝出发。手动寻找标签、开回起点，再按 Back 到绿框 |

```sh
./gradlew simAcceptance -Pscenario=pathfind-menu
./gradlew simAcceptance -Pscenario=pathfind-auto
./gradlew simAcceptance -Pscenario=pathfind-teleop
./gradlew simAcceptance -Pscenario=pathfind-three-post
./gradlew simAcceptance -Pscenario=restart
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=5.35,4.35,10"
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=4.65,3.65,-10"
./gradlew simAcceptance -Pscenario=pathfind-cancel "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-reject "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-blocked-start "-Dfrc.sim.pose=7.2,4,0"
./gradlew simAcceptance -Pscenario=pathfind-blind "-Dfrc.sim.pose=9.8,4,0"
./gradlew simAcceptance -Pscenario=pathfind-auto -Pworld=2025
./gradlew simAcceptance -Pscenario=pathfind-teleop -Pworld=2025
```

- 实际路线从估计位置规划，不重置起点。练习图绕岛、硬柱和坡到绿框，柱门关闭。单点 Auto 和 Back 共用[练习终点](../../src/main/java/frc/robot/field/FieldConstants.java)，即使离目标很近也要等待搜索。已知可直达的近点用[驾驶对位](coordinates-config.md#驾驶辅助的目标坐标)。
- 年度两条命令分别换成 2024、2025、2026。起终点直线必须经过 Stage 西支脚、蓝 Reef 或蓝 Hub。对照参考和真值逐段扣除保险杠外接半径，距障碍与内墙至少 5 cm，全程无新增接触。检查 2025 终点到 Barge 的余量。
- 等路最多 1 s，期间停车。总预算 14 s，融合位置与参考的跟随偏差超过 25 cm 即中止。另查真值与参考的偏差，动态终点进入 1 cm 后才开始稳定计时。按[稳定门](#自动路线如何判定停车)检查末端速度、预测和连续稳定，再观察 0.65 s。成功后继续按住 Back 不重跑。单点和多点都只跟随一条时间轨迹。多点接完所有门再建轨，只在终点停车。均不感知移动对手。
- `pathfind-cancel` 分段检查松键、推杆接管、移动后重试、锁轮、断连、禁用和 Auto 切手动。`pathfind-reject` 拒绝红方和未知联盟。`pathfind-blocked-start` 要求定位已确认但起点在禁行格。拒绝时请求数为零，车辆停住。详见[驾驶站操作](../../src/simtest/java/frc/robot/course/PathfindScenarios.java)与[独立日志判定](../../src/simtest/java/frc/robot/course/PathfindChecks.java)。

### 相机装偏与短时失视

```sh
# 只遮住左前镜头，另外两台正常
./gradlew simAcceptance -Pscenario=arena-optics -Pcondition=blind -Dfrc.sim.vision.streams=false

# 实装向左偏 20 mm，仍按图纸安装位置解算
./gradlew simAcceptance -Pscenario=arena-vision -Pcondition=offset -Dfrc.sim.seed=6766 -Dfrc.sim.vision.streams=false
```

静止试验的 `-Pcondition` 可选 nominal、offset、blind、jitter。依次为原装、左前向左偏 20 mm、启动后 0.50–1.20 s 左前失视、各镜头延迟标准差 8 ms。核对 `Simulation/Optics/<相机名>/ProjectedAt` 与 `ReportedAt`，前者决定遮挡，后者来自原生帧。沿 `Sequence` 核对 `Vision/Frames`、`Vision/Decisions` 和 `Drive/Vision`。遮挡时镜头在线，照常交付空帧。

移动试验在禁用时等 2.5 s，供电 NORMAL、定位就绪后从 (2,1) 在 Teleop 用 0.60 推杆前进、回中、后退、回中。每段驱动 1.15 s，回中分别 0.72 s 和 1.0 s。`-Pcondition` 分别选 nominal、offset（左前向左偏 20 mm）和 reverse（向右偏 20 mm）。固定输入和种子，按前进、后退和停车窗核对相机、实际权重、沿途误差、精定位许可与漂移。改变权重时只改机器人 VisionConfig，复测后恢复。

### 电池和升梯先后顺序

```sh
./gradlew simAcceptance -Pscenario=arena-power -Pbattery=agm -Pcondition=weak -PloadTiming=together
./gradlew simAcceptance -Pscenario=arena-power -Pbattery=agm -Pcondition=weak -PloadTiming=stagger
```

两次都等冷启动和回压，再沿 y=1 全推 1 s。十字键上按 0.12 s，第一条和底盘同时，第二条晚 1 s。看 3 m 到线、到达上位和两者都完成的用时。原车会随动作和供电改变限流，先核对实际负载重叠、电压、确认写入和恢复，再比较耗电。明显重叠按行走与升梯同时超过 5 A 计。制动后最终行程不同，不能直接把能量较少称为节电。

训练场默认 `agm`。用 `nominal`、`weak`、`partial` 分别代表满电、高内阻、半电。物理初值是[试验假设](../../specs/20261221-frc-simulation/plan.md#电池计算和初值)。年度 WPILib 默认函数用 `-Pbattery=wpilib -Pcondition=nominal`，没有剩余电量。批量跑可加 `-Dfrc.sim.vision.streams=false`，保留相机投影和原生帧。对比前查 `Simulation/Battery/RunValid` 和物理丢时。失效样本与任务失败分开记录。

### 跨禁用与三桩重启

```sh
./gradlew simAcceptance -Pscenario=arena-power-cycle
./gradlew simAcceptance -Pscenario=arena-power-cycle "-Dfrc.sim.pose=2,1.2,0"
./gradlew simAcceptance -Pscenario=restart
```

电池场景在同一世界里两次启动 Teleop，检查禁用时的滑行、停车、待机和再加速。`restart` 从 (1.20,4.00,0°) 跑三桩，第八门后仍在跟随且车头已偏转至少 10° 时禁用。确认停车后用手柄按融合位姿归位，再启动同一 Auto。验证第二次从第一门开始，跑完 16 门和六圈。

直接对位、Auto 和 Back 共用[控制器参数](../guidance/tuning.md#三桩在线调参)。对照时用原有驾驶站和 NT 客户端，核对启动输入、跟随采用值和结果。按原始时间戳量交付和首次发速延迟，另报整车周期。

## 1. Sim IO 能力

| 组件 | 怎样让真实控制代码在 SIM 获得输入并执行输出 |
| --- | --- |
| `DriveIOSim` | 继承 `DriveIOPhoenix`，把四组设备端口交给 [Combat A 接线](../../simulation/robots/combat-a/java/combata/CombatASimulation.java)。取实际转矩电流，按轮地力、惯量和碰撞推进轮轴和机身，回填电机、绝对编码器和 Pigeon。启动可用 `-Dfrc.sim.pose=x,y,角度` 摆车。之后 `resetPose` 只改估计 |
| PhotonVision | [相机生产端](../../simulation/robots/combat-a/java/combata/installation/InstalledCameras.java)从实际车身姿态和实际安装位置投影，复用实车读取与 `PhotonFrameAdapter`。用 `-Dfrc.sim.seed` 固定相机随机种子，用 `-Dfrc.sim.vision.streams=false` 关闭视频流，保留解算 |
| Limelight | 官方仿真使用同一机身和场地，开启角点，沿用实车读取与 `LimelightFrameAdapter`。单路与混接见 `MixedVisionTest`，关闭角点的对照见 `LimelightFrameAdapterTest`。默认三台 PhotonVision。SubZero 左侧两台 PhotonVision，右侧两台 Limelight |
| `LightsIOSim` | 复用逻辑渲染器，记录动画槽切换与重连失效，不接 CAN |
| `ElevatorIOSim` | 继承 `ElevatorIOPhoenix`，默认车连接 WPILib ElevatorSim，SubZero 连接 MuJoCo 两级滑轨。电梯初始位置 0.60 m，转子读数带 0.30 m 偏置。到达限位后模型停止，Phoenix 产生堵转电流，原 IO 完成复位 |
| `ArmIOSim`、`IntakeIOSim` | 仅 SubZero。继承 Phoenix 读写端，反馈枢轴与辊相位、CANcoder、挡光和供电。物料事件见[手动入口](../../dashboards/advantagescope/README.md#subzero-2025) |
| [OnboardPower](../../simulation/robots/combat-a/java/combata/installation/OnboardPower.java) | 采集默认车 10 台或 SubZero 15 台电机的供电电流和常驻负载，结算电池后更新主控、配电和设备。原 `PowerIOReal` 照常读取 HAL。保护只看记录过的输入 |
| [RobotContainer.create](../../src/main/java/frc/robot/RobotContainer.java) | 各模块 Assembly 按 SIM 选择 IO，再由唯一构造器接线，运行相同控制逻辑。在线且地图有效时用合成直线预热规划和跟随，联盟取自容器统一入口（框架 `MatchState`）。 |

按[开发入门](../guidance/development.md#sim-io-实现与仿真验收)判断是否同步 Sim IO。改物理模型或 Sim IO 行为后跑定位/视觉测试。

## 2. 启动与输入

从[验收操作](../guidance/acceptance.md)选择输入，自动执行用 `./gradlew simAcceptance -Pscenario=名称`。每个场景各起一个进程，`restart` 在同一进程里启动两次同一个三桩 Auto。按[日志契约](logging.md)确认本次日志、驾驶站连接、联盟、模式与选项。

[整车检查](../../src/simtest/java/frc/robot/RobotBehaviorTest.java)逐次比对 `DriverStation/Enabled` 和 `SuperstructureRoot`。启动的第一帧应出现 `INITIALIZE`，停止的第一帧应出现 `INTERRUPT`，避免回放提前或滞后一轮。最后确认底盘 Idle 和驾驶站断开。缺少新输入或相应事件即失败。

默认蓝方 1 号站。机器人通过 `MatchState` 读联盟。实时寻路只接受蓝方，未知或红方均停车。

### 自动路线如何判定停车

用[单点与三桩的独立检查](../../src/simtest/java/frc/robot/course/PathfindChecks.java)核对本场目标。中断段另外检查运动、取消和停车。

1. **稳定停车**。控制器在估计位置误差 ≤ 1 cm 且满足[速度与航向条件](../guidance/tuning.md#参数边界)时开始计时。验收从成功时刻回查至少 100 ms，确认成功前处于 `SETTLING` 并请求零速度。实测平移速度 ≤ 0.10 m/s、角速度 ≤ 0.12 rad/s，融合位姿和按实测速度外推 0.10 s 的位姿都在 3 cm、1.5° 内。
2. **交还底盘**。成功后继续观察至少 0.65 s。Auto 保持 Idle，Back 保持按下、不得再起步。末 100 ms 里实测速度和仿真真值都要停稳。
3. **停车后的偏差**。在观察窗内分别检查融合与真值的最大位置和航向偏差，任一帧超过 3 cm 或 1.5° 判整车失败。保留控制程序原结果。

## 3. 可执行场景

用 `./gradlew simScenarios` 查全部名称。下表列遥控与电梯。其他场景按任务查[物理训练场](#物理训练场)、[动态寻路](#动态寻路)、[跨禁用与三桩重启](#跨禁用与三桩重启)和[分轴响应](#底盘分轴响应)。

| 名称 | 要怎样操作 | 本次必须看到什么 |
| --- | --- | --- |
| `teleop` | Teleop 下前推左杆、回中，按右主键进入侧向对齐，拨右杆接管，继续按住、松开重按、断开手柄 | 端口 0 已连接，Forward、速度请求和模型运动对应。接管为 MANUAL_OVERRIDE，持续按住不重启，重按产生新初始化，断连后 CANCELLED 和 Idle |
| `elevator` | Teleop 冷启动复位，按上并松开，成功后再按下并松开 | Initialized 由假变真，复位在零位。两次 D-pad 上升沿对应 MOVE_UPPER / MOVE_LOWER，观察运动、目标、停稳、请求 SUCCESS 和状态回到 IDLE。禁用后请求 IDLE |

以下是额外诊断或手动扩展项。按任务选择，标准场景通过不能推出下列项目都已验收。

### 自动失败与交接

- `RobotState/Pose/Precise` 变假时，核对同拍 `Pathfinding/Result=FAULT` 和停车。调度器已取消时查看 `Scheduler/Events`、驾驶站、手柄输入和实际输出。
- 单点和 Back 只调度 `PathfindToPose`，三桩调度 `PathfindThroughPoses`。未启动的预览不应调度任一命令。[三门路线](../../src/test/java/frc/robot/pathplanning/NavigatorTest.java)检查过门通知、连续跟随、终点停车、取消和超时。[容器测试](../../src/test/java/frc/robot/RobotContainerTest.java)核对预览或过门前取消时没有动作，停稳后原有根图只收到一次请求。
- 在相同禁用 SIM 场景用一个 NT 客户端依次订阅摘要和全部 AdvantageKit 键。统一订阅周期，跳过初次同步后统计接收字节增量。恢复时核对 Issues 发空数组。

## 4. 补充检查

### 电梯复位

| 场景 | 输入 | 观测字段 | 结束判据 |
| --- | --- | --- | --- |
| 上电复位 | 启动 SIM，开启遥控模式，不按键 | `Elevator/Initialized`、`Elevator/Position`、`Elevator/Inputs/StatorCurrentAmps`、`Superstructure/State` | 电梯下降到 0 m；到底后定子电流升高；`Initialized` 由假变真，此时 `Position` 为 0 m；`State` 为 `IDLE` |
| 复位后请求 | 接上一场景，按十字键上 | `Superstructure/State`、`Elevator/Position`、`Elevator/Goal` | 状态依次为 `IDLE`、`MOVE_UPPER`、`IDLE`；`Position` 到达 1.10 m |

### 配电保护

| 场景 | 输入 | 观测字段 | 结束判据 |
| --- | --- | --- | --- |
| 配电 | 在本机 DS 启动遥控，等电梯复位后按十字键上，再等到位或改下行 | RobotState/Power、Drive/Power、Elevator/Power 和各台 LimitStatus、LimitConfirmedAmps | 上行中仅行走变为每台 40 A，无保护时到位或改下行恢复。节电时行走 40 A，危机时 30 A。核对逻辑目标和硬件确认 |
| 保护和回放 | 普通测试注入 10.1 V 后恢复健康，另用 SIM 日志跑 REPLAY | Profile、Reason、ValidMotors、MissingInputs 和 CapAmps | 当周期进入危机，连续健康 2 秒退节电，再 2 秒解除。同版日志重算一致。普通测试另查两路电压都无效时立即进入危机。禁止用实车人为拉低电压 |

### 底盘分轴响应

桌面用 `steer-response`、`drive-response-forward`、`drive-response-reverse` 分开检查目标、实际模式、逐轮时效、带符号电流、真值与停车。`sysid-drive-cancel` 和 `sysid-steer-cancel` 检查各轴辨识中断后回到 Idle。命令、停止条件与实验记录见[底盘试验卡](../guidance/drive-validation.md)。

### 驾驶辅助

本节是默认车的操作。SubZero 的 Back 用于换侧，按键见[赛题手柄](../../dashboards/advantagescope/README.md#subzero-2025)。

主按钮按手柄右侧四个键的位置命名。下表从上到下为同时按住时的优先顺序，详见[按键映射](../../src/main/java/frc/robot/controls/DriverIOGamepad.java)和[优先级判断](../../src/main/java/frc/robot/controls/DriverControls.java)。

| 按住 | 行为 |
| --- | --- |
| 下 | X 形锁轮 |
| 左 | 完整对位。先到接近点，再到目标点。已经接近时直接去目标点 |
| 右 | 侧向对齐。驾驶员控制进退，程序校正侧偏和朝向 |
| 上 | 保持按下时的车头朝向，驾驶员控制平移 |

实车和桌面蓝方均可[按住 Back 寻路](#动态寻路)。锁轮优先。Back 和任一对位或保向同时按下会取消辅助。平移原始合量超过 0.25 或转向绝对值超过 0.15 时驾驶员接管。断连、换模式或起步未停稳都要松开再按。

锁轮、接管、失效或高优先级辅助退出后，松开所有辅助键再重按。平移始终按联盟视角，Start 和 LB 不改变参考。`teleop` 在转向和重连后复查同向推杆的实际场地位移。蓝方[练习目标](../../src/main/java/frc/robot/field/FieldConstants.java)为 (3 m, 3 m, 0°)，红方按场地换边。仅在已确认净空的区域使用。详见[对位目标和接管条件](coordinates-config.md#驾驶辅助的目标坐标)。

在桌面 SIM 选已知联盟。蓝方从 (2 m, 2 m, 0°) 开始，红方使用对应的换边起点。对位需要 `PoseState.precise()`。观察 `Assist/Stage`、`TargetPose`、`Result`、`OnLine`、`AtGoal`、底盘请求和灯效任务。

1. 按住右侧主按钮，先松杆等待到线，再沿目标轴进退。到线可以持续为真，AtGoal 保持假。横向拨杆超过 0.25 应交还底盘并释放辅助灯效。继续按住不得自动重启。
2. 全部松开后按住左侧主按钮。观察接近点、最终点只切换一次，进入最终容差并稳定后才有到位灯。到位后重新按下不会退向接近点。
3. 同按左右、叠加锁轮，分别松开高优先级按键。确认低优先级没有自行接管。断连、禁用和定位不足也要验证松开重按。未知联盟时按住对位应保持停车。

## 5. 误差记录

记录各场景的起点、种子、启动与停止时刻、结果和日志路径。有轨迹目标时分别记录 GroundTruth 和 FusedPose 在结束与停车观察期末对独立预期终点的位置和朝向误差。原始日志和过程素材放被忽略的 `logs/` 或 `.trae/`。报告使用的 AdvantageScope 截图按[带图验收报告](../guidance/acceptance.md#带图验收报告)入库。临时分析脚本放项目外用 `-I` 运行。
