# 仿真验证场景

用相同机器人程序、驾驶站和手柄输入测试。Phoenix 模拟设备的控制与限流，MuJoCo 计算车身和车轮的实际运动。控制只读设备。整车检查再从当次日志比较指令、读数和实际运动。

旧版场景起点统一 `2,2,0`（与 straight/arc 练习轨迹的起点一致）。命令从当前任务工作区执行；Windows PowerShell 把 `./gradlew` 换成 `.\gradlew.bat`。

## 物理训练场

用 `./gradlew simAcceptance -Pscenario=arena-contact` 检查顶墙和退离。完整场景名以 `simScenarios` 为准。默认蓝方。训练专项按场景选择摆位（可用 `-Dfrc.sim.pose=x,y,yawDegrees` 明确覆盖）。设备每 5 ms 更新，物理每 1 ms 推进。活动期间丢时或事件溢出判无效。接触记录、真值和计时只作观察。

| 场景 | 要回答的问题 |
| --- | --- |
| arena-drive、arena-grip | 能否转舵、前进、停车与断连退出。后者带 `-Pcondition=nominal`，另试 slick、heavy、worn 对照起步、刹停与轮程 |
| arena-contact、arena-field | 顶住中央障碍能否退开，车能否通过红方窄门并撞到末柱 |
| arena-optics | 原装、左前实装横移 20 mm、单镜头遮挡、延迟抖动下，三台镜头是否分别拍摄和交付，哪些帧被接纳 |
| arena-vision | 只调整左前相机的平移标准差系数，自动直线的定位、停车和精定位许可会怎样变化 |
| arena-passage | 在 2024 穿过 Stage 支柱，在 2025 从 Barge 中心支撑南边穿过，在 2026 沿南侧 Trench 通过 |
| arena-power | 同时加速升梯或延迟升梯，记录三米线、电梯上位、压降、恢复与限流实际确认 |
| arena-power-cycle | 自动中途禁用，再开手动。按周期复算支路与全车电量，检查停机待机与连续耗电 |
| arena-ramp | [比较快慢与方向](#冲坡回中和托底)，验证真腾空、空中撤销动力、不同梁高的受阻情况和两条北绕线 |
| arena-north | 从北柱外侧无碰撞通过，四轮在三个截面的抓地上限与本车平地值相同 |
| arena-tour、arena-obstacle | 同一局能否从蓝方桩区开到红方再回来。机器人能否随选择切换自动预览，自动能否绕中央障碍、穿窄门、绕末柱、停进框 |
| arena-straight、arena-blocked | 同一条直线在空地上停准，在受阻时如实退出 |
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
./gradlew simAcceptance -Pscenario=course-auto -Pcourse=sprint -PwheelWearMm=1
```

两项轮胎参数可分别或同时用于训练世界，包括历年地图。只给参数不接驾驶站时没有指令输入。回放不创建仿真设备。`arena-grip` 与 `course-auto` 的旧条件 `slick`（倍率 0.5）和 `worn`（半径减 2%）仍可用，不能与任一显式轮胎参数叠加。`heavy`、`weak` 等保留各自原有适用范围。用相同档位、初态和输入配对，先看实际抓地上限、滑速、转过的圈数和停车距离，再看纯里程与融合位置分别差多少。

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

历年场地支持手动驾驶、`arena-field`、`arena-passage` 和下方两项年度寻路。`arena-passage` 和年度寻路必须明确选择 2024、2025 或 2026。其余整车场景沿用各自的场地限制。

```sh
./gradlew simAcceptance -Pscenario=arena-field -PsimWorld=2025
./gradlew simAcceptance -Pscenario=arena-passage -PsimWorld=2025
```

把年份换成 2024 或 2026 即可重跑。第一条要求车撞到图纸上的固定实体，最大前进位置距手算车心 ≤25 mm，并能退离。第二条从开口前向 +X 直行，要求越过远侧截面、全程不碰、松杆后停稳。两条都核对当年的原生标签和内框。换年度不重用训练路线。具体尺寸和近似见[地面结构](../../specs/20261221-frc-simulation/research.md#历年地面结构如何复核)。

### 动态寻路

用 `./gradlew simAcceptance -Pscenario=pathfind-menu -PsimWorld=practice` 核对原生菜单。普通训练场 Auto 有单目标和三桩。加 `-Pcourse=pathfind-short` 的短程训练只显示单目标。把场地参数换成 `-PsimWorld=2025` 时也只有单目标。断连重连和旧 ID 不得启动同名 Utility。示例与旧轨迹回归会额外加载历史 Auto，不能用来数日常选项。

短程从 (6.3,3.1,0°) 到 (9.9,3.1,−45°)，仅保留 3、4、11、12 号标签。车头向右偏 45° 停车，让后镜看向 12 号标签。使用训练场原图和全场通用约束，检查绕岛、实体净距和停车。局部标签不可见时拒绝运动。以下命令均在桌面运行。

```sh
./gradlew simAcceptance -Pscenario=pathfind-auto -Pcourse=pathfind-short
./gradlew simAcceptance -Pscenario=pathfind-teleop -Pcourse=pathfind-short
./gradlew simAcceptance -Pscenario=pathfind-cancel -Pcourse=pathfind-short
./gradlew simAcceptance -Pscenario=pathfind-auto -Pcourse=pathfind-short "-Dfrc.sim.pose=6.1,3.3,10"
./gradlew simAcceptance -Pscenario=pathfind-auto -Pcourse=pathfind-short "-Dfrc.sim.pose=6.5,2.9,-10"
./gradlew simAcceptance -Pscenario=pathfind-auto -Pcourse=pathfind-short "-Dfrc.sim.pose=5.7,3.1,0"
./gradlew simAcceptance -Pscenario=pathfind-blind -Pcourse=pathfind-short "-Dfrc.sim.pose=2,1,180"
```

下面验证普通场地。

训练场蓝方的 `practice-three-post` 从实际定位接入。默认摆位在框外，请显式传入框内的合理位置。检查北向入口，按顺序穿过 15 个测量门，在第 16 门稳定停车。按真值累计车头转角，要求八字绕行期间连续自转六圈，累计角度误差不超过 1.5°。保留接入全程，按首门拆分比较。详见[三桩验收](../../specs/20261226-route-speed-planning/test-plan.md#r5-增量)。

蓝方在禁用时确认位置。自动选 `practice-pathfind`，手动等车停稳再按住 Back。定位精度看 `RobotState/Pose/Precise`，就绪和失败原因见[日志](logging.md#动态寻路)。换年度要重启进程，障碍图和目标按[场地](../../src/main/deploy/README.md#动态寻路和地图)自动选好。

```sh
./gradlew simAcceptance -PsimWorld=practice -Pscenario=pathfind-three-post "-Dfrc.sim.pose=1.20,4.00,0"
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=5.35,4.35,10"
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=4.65,3.65,-10"
./gradlew simAcceptance -Pscenario=pathfind-teleop "-Dfrc.sim.pose=9.8,4,0"
./gradlew simAcceptance -Pscenario=pathfind-cancel "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-reject "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-blocked-start "-Dfrc.sim.pose=7.2,4,0"
./gradlew simAcceptance -Pscenario=pathfind-season-auto -PsimWorld=2025 "-Dfrc.sim.pose=2.25,4.05,0"
./gradlew simAcceptance -Pscenario=pathfind-season-teleop -PsimWorld=2025 "-Dfrc.sim.pose=2.25,4.05,0"
```

- 历史兼容场景 `pathfind-auto` 和 `pathfind-season-auto` 先切换 `straight` 预览。自动从启动时估计位置规划。不得重置起点。训练场绕岛、硬柱和坡到绿框，柱门关闭。柱前与岛前的冷启动没有足够的标签，脚本用两个手动准备段开到可见处、禁用确认，再驶回给定摆位。只有日志验收读取仿真真值。
- 年度两条命令分别换成 2024、2025、2026。起终点直线必须经过 Stage 西支脚、蓝 Reef 或蓝 Hub。对照参考和真值逐段扣除保险杠外接半径，距障碍与内墙至少 5 cm，全程无新增接触。检查 2025 终点到 Barge 的余量。
- 等路最多 1 s，期间停车。总预算 14 s，融合位置与参考的跟随偏差超过 25 cm 即中止。另查真值与参考的偏差，动态终点进入 1 cm 后才开始稳定计时。按[稳定门](#自动路线如何判定停车)检查末端速度、预测和连续稳定，再观察 0.65 s。成功后继续按住 Back 不重跑。单目标只接受一条路径。多点任务先预检全程，明确停车并等动作后才从实测位置重建余段。均不感知移动对手。
- `pathfind-cancel` 分段检查松键、推杆接管、移动后重试、锁轮、断连、禁用和自动切手动。`pathfind-reject` 拒绝红方和未知联盟。`pathfind-blocked-start` 要求定位已确认但起点在禁行格。拒绝时请求数为零，车辆停住。详见[驾驶站操作](../../src/simtest/java/frc/robot/course/PathfindScenarios.java)与[独立日志判定](../../src/simtest/java/frc/robot/course/PathfindChecks.java)。

### 相机装偏与短时失视

```sh
# 只遮住左前镜头，另外两台正常
./gradlew simAcceptance -Pscenario=arena-optics -Pcondition=blind -Dfrc.sim.vision.streams=false

# 实装向左偏 20 mm，仍按图纸安装位置解算
./gradlew simAcceptance -Pscenario=arena-vision -Pcondition=offset -Dfrc.sim.seed=6766 -Dfrc.sim.vision.streams=false
```

静止试验的 `-Pcondition` 可选 nominal、offset、blind、jitter。依次为原装、左前向左偏 20 mm、启动后 0.50–1.20 s 左前失视、各镜头延迟标准差 8 ms。核对 `Simulation/Optics/<相机名>/ProjectedAt` 与 `ReportedAt`，前者决定遮挡，后者来自原生帧。沿 `Sequence` 核对 `Vision/Frames`、`Vision/Decisions` 和 `Drive/Vision`。遮挡时镜头在线，照常交付空帧。

移动试验在禁用时等 2.5 s，保护回到 NORMAL、定位就绪后沿 straight 开 2 m。选 nominal、offset 或 reverse（向右偏 20 mm）。比较不同权重时，固定输入和种子，只在机器人 VisionConfig 改左前相机平移标准差系数，如 0.025、0.05、0.10 m，值越大越不信任这台相机。逐次重启并核对原帧和实际权重，最后恢复配置。仿真器只改变安装与曝光条件。对比停车、沿途误差、误许精定位的秒数和保护状态。见[试验记录](../../specs/20261221-frc-simulation/report.md)。

### 电池和升梯先后顺序

```sh
./gradlew simAcceptance -Pscenario=arena-power -Pbattery=agm -Pcondition=weak -PloadTiming=together
./gradlew simAcceptance -Pscenario=arena-power -Pbattery=agm -Pcondition=weak -PloadTiming=stagger
```

两次都等冷启动和回压，再沿 y=1 全推 1 s。十字键上按 0.12 s，第一条和底盘同时，第二条晚 1 s。看 3 m 到线、到达上位和两者都完成的用时。原车会随动作和供电改变限流，先核对实际负载重叠、电压、确认写入和恢复，再比较耗电。明显重叠按行走与升梯同时超过 5 A 计。制动后最终行程不同，不能直接把能量较少称为节电。

训练场默认 `agm`。用 `nominal`、`weak`、`partial` 分别代表满电、高内阻、半电。物理初值是[试验假设](../../specs/20261221-frc-simulation/plan.md#电池计算和初值)。年度 WPILib 默认函数用 `-Pbattery=wpilib -Pcondition=nominal`，没有剩余电量。批量跑可加 `-Dfrc.sim.vision.streams=false`，保留相机投影和原生帧。对比前查 `Simulation/Battery/RunValid` 和物理丢时。失效样本与任务失败分开记录。

### 同一场地的绕桩与长边折返

按[摆场单](../../simulation/fields/practice/README.md)摆车，自动路线见[机器人部署资源](../../src/main/deploy/README.md)。人开时在 Utility → Course 选择，固定训练的 `-Pcourse` 只配置模拟起点。整车脚本默认使用 Utility，明确加 `-Ppace=standard` 或 `-Ppace=open` 时回归历史 Auto。换路线不搬车。

```sh
./gradlew simAcceptance -Pscenario=course-auto -Pcourse=double-eight
./gradlew simAcceptance -Pscenario=course-auto -Pcourse=slalom -Ppace=open
./gradlew simAcceptance -Pscenario=course-select -Pcourse=double-eight
./gradlew simAcceptance -Pscenario=course-cancel -Pcourse=double-eight
./gradlew simAcceptance -Pscenario=course-blocked -Pcourse=sprint
./gradlew simAcceptance -Pscenario=arena-obstacle
```

另用 `./gradlew simAcceptance -Pscenario=course-unreviewed -PsimWorld=2025` 验证固定穿桩在未核准地图上拒绝启动。即使起点和终点可用，中间仍可能穿过 Reef。

上面六条依次检查标准双 8、开放穿桩、切换预览与联盟、双 8 中断、折返受阻和穿门绕柱。用 `Auto/TrajectoryName` 和 `Auto/Phase` 找机器人实际跟随的采样点。比较跟随目标、融合与实际位置，检查到位、取消或受阻后的停车。手动漏桩、逆行或跨区都可以自由继续开。

### 固定轨迹试调

AI 先在项目根目录运行下面的场景，另一个终端用同一工作树的项目 Python 环境，以本次 Gradle 输出的 `log=` 绝对路径替换 `SOURCE`。一组只启动一个机器人进程，客户端不控制驾驶站。标准档省略 `-Ppace`。只运行 SIM，不连接实车。

```sh
./gradlew simAcceptance -Pscenario=course-tuning -Pcourse=sprint -Dfrc.sim.vision.streams=false
```

```sh
"$AGENT_VENV/bin/python" scripts/tune_course.py status --sim --source "$SOURCE"
"$AGENT_VENV/bin/python" scripts/tune_course.py session --sim --source "$SOURCE" \
  --course sprint --axis kpXy --steps 0,1,0
```

- `course-tuning` 各以 `sprint / kpXy`、`slalom / kpHeading` 和 `double-eight / kpXy` 运行，场景和客户端路线同步修改。第二轮可明确指定一个非零合法档。先查[实际采用值与状态](logging.md#固定轨迹试调)，再查原有跟随与停车判据。每轮核对车身在起点 3 cm、1.5° 内，供电正常，启动前电压中位数相对首轮变化不超过 0.5 V。车身不会自动搬回起点。
- `course-tuning-reject` 配 `-Pcourse=sprint`，不提交申请，检查拒绝、停车与普通预览。取消和过期也用折返，把客户端命令换成 `offer --sim --source "$SOURCE" --course sprint --axis kpXy --step 1`。
- `course-tuning-cancel` 申请一次，核对运动中禁用和遥控接回。`course-tuning-expire` 分别在切回普通项目、驾驶站断开、停发三次操作中检查资格失效。前两次客户端报失效，等重选后再开下一次。第三次在 `ready=true` 后关闭写端，保留只读连接，等待机器人过期拒绝。负例按日志与 JUnit 判断，客户端中断不算采用成功。

### 五轮对照与离线复算

先完成上面的三轮验证，再从独立初态开始。将场景换成 `course-search`，沿用 `-Pcourse=sprint`。等本次 `log=` 后运行第一条客户端命令。最后等场景和客户端都结束，对同一文件执行第二条。

```sh
"$AGENT_VENV/bin/python" scripts/tune_course.py session --sim --source "$SOURCE" \
  --course sprint --axis kpXy --allowed-steps=-1,0,1 --rounds 5
"$AGENT_VENV/bin/python" scripts/tune_course.py score --source "$SOURCE"
```

按 [T8](../../specs/20261226-tunable-trials/test-plan.md#t8-第二阶段的五轮决策与独立复验--fr-007fr-008) 留存标准输出。第三轮后要能先找到 `decision`，再找到第四轮申请和实际采用的档位。第五轮实际恢复到 0 档。任一轮不合格时立即停止，记录首错，不把短日志当作完整组。只在同一工作树、同一版本和未改动的轨迹文件上做离线复算。`score` 不连接 NT。

## 1. Sim IO 能力

| 组件 | 怎样让真实控制代码在 SIM 获得输入并执行输出 |
| --- | --- |
| `DriveIOSim` | 继承 `DriveIOPhoenix`，把四组设备端口交给 [Combat A 接线](../../simulation/robots/combat-a/java/combata/CombatASimulation.java)。取实际转矩电流，按轮地力、惯量和碰撞推进轮轴和机身，回填电机、绝对编码器和 Pigeon。启动可用 `-Dfrc.sim.pose=x,y,角度` 摆车。之后 `resetPose` 只改估计 |
| PhotonVision | [相机生产端](../../simulation/robots/combat-a/java/combata/installation/InstalledCameras.java)从实际车身姿态和实际安装位置投影，复用实车读取与 `PhotonFrameAdapter`。用 `-Dfrc.sim.seed` 固定相机随机种子，用 `-Dfrc.sim.vision.streams=false` 关闭视频流，保留解算 |
| Limelight | 官方仿真使用同一机身和场地，开启角点，沿用实车读取与 `LimelightFrameAdapter`。单路与混接见 `MixedVisionTest`，关闭角点的对照见 `LimelightFrameAdapterTest`。默认三台 PhotonVision |
| `LightsIOSim` | 复用逻辑渲染器，记录动画槽切换与重连失效，不接 CAN |
| `ElevatorIOSim` | 继承 `ElevatorIOPhoenix`，由桌面端将 Phoenix 与 WPILib ElevatorSim 连接。电梯初始位置 0.60 m，转子读数带 0.30 m 偏置。到达限位后模型停止，Phoenix 产生堵转电流，原 IO 完成复位 |
| [OnboardPower](../../simulation/robots/combat-a/java/combata/installation/OnboardPower.java) | 采集十台电机的供电电流和常驻负载，结算电池后更新主控、配电和设备。原 `PowerIOReal` 照常读取 HAL。保护只看记录过的输入 |
| [RobotContainer.create](../../src/main/java/frc/robot/RobotContainer.java) | 各模块 Assembly 按 SIM 选择 IO，再由唯一构造器接线，运行相同控制逻辑。`AutoFactory` 预热轨迹缓存，联盟取自容器统一入口（框架 `MatchState`）。 |

按[开发入门](../guidance/development.md#sim-io-实现与仿真验收)判断是否同步 Sim IO。改物理模型或 Sim IO 行为后跑定位/视觉测试。

## 2. 启动与输入

从[验收操作](../guidance/acceptance.md)选择输入，自动执行用 `./gradlew simAcceptance -Pscenario=名称`。每个场景各起一个进程，`restart` 在同一进程里启动两次自动模式。按[日志契约](logging.md)确认本次日志、驾驶站连接、联盟、模式与选项。

[整车检查](../../src/simtest/java/frc/robot/RobotBehaviorTest.java)逐次比对 `DriverStation/Enabled` 和 `SuperstructureRoot`。启动的第一帧应出现 `INITIALIZE`，停止的第一帧应出现 `INTERRUPT`，避免回放提前或滞后一轮。最后确认底盘 Idle 和驾驶站断开。缺少新输入或相应事件即失败。

默认蓝方 1 号站。机器人统一通过 `MatchState` 读联盟，赛季路线按场地换边，练习路线只接受蓝方，未知保持未知。蓝方练习路线的预期终点由 [AutoChecks](../../src/simtest/java/frc/robot/auto/AutoChecks.java) 独立给出。终点相同的不同路线还需单独检查沿途形状。

### 自动路线如何判定停车

完成段包括 `straight`、`arc` 和 `restart` 重新启动后的弧线。取消段检查运动、取消与停车，无需到达终点。

1. **到位并减速**。按独立预期核对 `Auto/TargetPose`。从轨迹进度到达终点开始，成功前连续至少 100 ms 保持 `Drive/Request=Velocity` 且请求的线速度与角速度均为零。估计位置、最短朝向差、轮程线速度和角速度在这段时间到成功帧都要满足[停车条件](../../src/main/java/frc/robot/pathplanning/TrajectoryConstants.java)。最终核对同帧的 `SUCCESS` 与 `FINISH`。
2. **交还底盘**。成功后继续运行约 0.35 s，底盘全程保持 Idle。停止自动模式前最后 100 ms 内，`Drive/State/Velocity` 和 `RealOutputs/Simulation/TrueVelocity` 两组线速度、角速度均须在原限值内。缺少完整观测或超过限值就失败。
3. **停车后的偏差**。从成功帧到停止自动模式前，分别报告融合估计和模型真值相对预期终点的首末误差与峰值。任一帧超出 3 cm 或 1.5°，记录首次越界时刻并判整车验收失败。保留控制程序本身的完成结果，方便区分到位失败和停车后偏移。

## 3. 可执行场景

| 名称 | 要怎样操作 | 本次必须看到什么 |
| --- | --- | --- |
| `example` | 选 example，预览 straight，等待整个往返 | 去程在 (4, 2) 停稳，电梯到达 1.10 m 后启动 back，回到 (2, 2) 停车，Auto/Example 为 SUCCESS |
| `example-cancel` | 选 example，在等电梯时禁用 | ExampleAuto 取消，Auto/Example 为 INCOMPLETE，不启动返程 |
| `straight` | 启动前选 straight，等预览和定位就绪再开启自动模式 | FollowTrajectory 初始化，Phase 从零推进，Drive 下发速度且模型运动，在 (4 m, 2 m, 0 rad) 停稳，SUCCESS 和 FINISH 后保持 Idle |
| `arc` | 同上，改选 arc | 同样检查初始化、运动和退出，在 (4 m, 3 m, 1 rad) 停稳。即使控制报 SUCCESS，走到直线终点也必须失败 |
| `disable` | straight 运行中禁用 | 已实际运动，禁用引发 INTERRUPT 与 CANCELLED，Drive 持续 Idle，模型速度降到停车阈值内，无自行重启 |
| `restart` | arc 行驶中停止自动，手动驾驶回起点后再启动 | 第一段确认取消停车。第二段重新 INITIALIZE，Phase 从零推进，独立检查 arc 成功条件。重启前检查车身已回到起点 |
| `teleop` | Teleop 下前推左杆、回中，按右主键进入侧向对齐，拨右杆接管，继续按住、松开重按、断开手柄 | 端口 0 已连接，Forward、速度请求和模型运动对应。接管为 MANUAL_OVERRIDE，持续按住不重启，重按产生新初始化，断连后 CANCELLED 和 Idle |
| `elevator` | Teleop 冷启动复位，按上并松开，成功后再按下并松开 | Initialized 由假变真，复位在零位。两次 D-pad 上升沿对应 MOVE_UPPER / MOVE_LOWER，观察运动、目标、停稳、请求 SUCCESS 和状态回到 IDLE。禁用后请求 IDLE |

以下是额外诊断或手动扩展项。按任务选择，标准场景通过不能推出下列项目都已验收。

### 自动失败与交接

- 运行中若 `RobotState/Pose/Healthy` 变假，核对同拍 `Auto/Reason=POSE_UNHEALTHY`、`Auto/Result=FAULT` 和 `Drive/Request=Idle`。恢复后不可自行启动。
- 通过 [AutoFactoryTest](../../src/test/java/frc/robot/opmode/auto/AutoFactoryTest.java) 的原生协程示例检查两个门各触发一次、重启可重新触发、红蓝换边与首段重置一次。机构已就绪但首段超时、等待中抢占底盘或请求被替换时，续段不能启动。计划不连续或实际位置偏离时，续段应在发出运动请求前报 DISCONTINUITY，不能重置消除偏差。替换和不连续等反例由调度测试覆盖，正常往返和等电梯时取消另由整车场景验证。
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
| 配电 | 本机 DS 遥控使能，等电梯复位后按十字键上，再等到位或改下行 | RobotState/Power、Drive/Power、Elevator/Power 和各台 LimitStatus、LimitConfirmedAmps | 上行中仅行走变为每台 40 A，无保护时到位或改下行恢复。节电时行走 40 A，危机时 30 A。核对逻辑目标和硬件确认 |
| 保护和回放 | 普通测试注入 10.1 V 后恢复健康，另用 SIM 日志跑 REPLAY | Profile、Reason、ValidMotors、MissingInputs 和 CapAmps | 当周期进入危机，连续健康 2 秒退节电，再 2 秒解除。新日志重算一致，旧日志标缺失。禁止用实车人为拉低电压 |

### 底盘分轴响应

桌面用 `steer-response`、`drive-response-forward`、`drive-response-reverse` 分开检查目标、实际模式、逐轮时效、带符号电流、真值与停车。`sysid-drive-cancel` 和 `sysid-steer-cancel` 检查各轴辨识中断后回到 Idle。命令、停止条件与实验记录见[底盘试验卡](../guidance/drive-validation.md)。

### 驾驶辅助

主按钮按手柄右侧四个键的位置命名。下表从上到下为同时按住时的优先顺序，详见[按键映射](../../src/main/java/frc/robot/controls/DriverIOGamepad.java)和[优先级判断](../../src/main/java/frc/robot/controls/DriverControls.java)。

| 按住 | 行为 |
| --- | --- |
| 下 | X 形锁轮 |
| 左 | 完整对位。先到接近点，再到目标点。已经接近时直接去目标点 |
| 右 | 侧向对齐。驾驶员控制进退，程序校正侧偏和朝向 |
| 上 | 保持按下时的车头朝向，驾驶员控制平移 |

桌面蓝方另有[按住 Back 寻路](#动态寻路)。锁轮优先。Back 和任一对位或保向同时按下会取消辅助。平移原始合量超过 0.25 或转向绝对值超过 0.15 时驾驶员接管。断连、换模式或起步未停稳都要松开再按。

锁轮、接管、失效或高优先级辅助退出后，松开所有辅助键再重按。平移始终按联盟视角，Start 和 LB 不改变参考。`teleop` 在转向和重连后复查同向推杆的实际场地位移。蓝方[练习目标](../../src/main/java/frc/robot/field/FieldConstants.java)为 (3 m, 3 m, 0°)，红方按场地换边。仅在已确认净空的区域使用。详见[对位目标和接管条件](coordinates-config.md#驾驶辅助的目标坐标)。

在桌面 SIM 选已知联盟。蓝方从 (2 m, 2 m, 0°) 开始，红方使用对应的换边起点。对位需要 `PoseState.precise()`。观察 `Assist/Stage`、`TargetPose`、`Result`、`OnLine`、`AtGoal`、底盘请求和灯效任务。

1. 按住右侧主按钮，先松杆等待到线，再沿目标轴进退。到线可以持续为真，AtGoal 保持假。横向拨杆超过 0.25 应交还底盘并释放辅助灯效。继续按住不得自动重启。
2. 全部松开后按住左侧主按钮。观察接近点、最终点只切换一次，进入最终容差并稳定后才有到位灯。到位后重新按下不会退向接近点。
3. 同按左右、叠加锁轮，分别松开高优先级按键。确认低优先级没有自行接管。断连、禁用和定位不足也要验证松开重按。未知联盟时按住对位应保持停车。

## 5. 误差记录

记录各场景的起点、种子、启动与停止时刻、结果和日志路径。有轨迹目标时分别记录 GroundTruth 和 FusedPose 在结束与停车观察期末对独立预期终点的位置和朝向误差。原始日志和过程素材放被忽略的 `logs/` 或 `.trae/`。报告使用的 AdvantageScope 截图按[带图验收报告](../guidance/acceptance.md#带图验收报告)入库。临时分析脚本放项目外用 `-I` 运行。
