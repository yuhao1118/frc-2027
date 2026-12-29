# AdvantageScope 布局

`auto.json` 由 AdvantageScope 27.0.0-beta-2 导出。`drive.json` 与 `vision.json` 沿用 4.x 原生布局，27 版的 ascope CLI 不能直接导入它们。三者的场地页用内置 `FRC:Axes` 坐标网格，不依赖私有模型。

导入匹配版本的布局，打开本次 `source.wpilog`。运行 `simAcceptance` 后按终端输出找文件，手动 SIM 则看 `logs/`。

`auto.json` 的蓝线是 `/RealOutputs/Pathfinding/Phase`，表示轨迹进度秒数。机器人等待过门时它可以停住，实际耗时看横轴。

四种颜色对应 GroundTruth、FusedPose、OdometryOnly、TargetPose，均为固定蓝方坐标。底盘图显示速度/供电，视觉图显示残差与决定，自动图显示阶段和灯效来源。灯效与调度信息取自完整 Robot 日志。

布局采用 AdvantageScope 原生保存格式，直接在软件中导入和调整。字段绑定按实际日志键维护，不添加版本、来源数量或 JSON 结构的项目检查器；导入与交互结果按实际运行记录填写。

三维识别线按下面步骤绑定。完整 NT 连接的计算输出在 `/AdvantageKit/RealOutputs/`；AKit 连接和原日志省去 `/AdvantageKit` 前缀，重算日志使用 `/ReplayOutputs/`。

1. 在 3D Field 中把 `RobotState/Pose/FusedPose` 绑定为机器人。检查物理真值时另用 `Simulation/GroundTruth`，两者含义不同。
2. 把 `Vision/front-left/TagPoses`、`Vision/front-right/TagPoses`、`Vision/rear/TagPoses` 分别拖到该机器人下面，选择 Vision Target，命名为对应相机。
3. 分别开关三个子项，验证相机来源。标签终点来自布局 Pose3d，保留高度和旋转；没有检测目标时数组为空，识别线清除。
4. 原先绑定的二维 `VisionSystemSim-main/Sim Field/visibleTargetPoses` 子项从识别线列表移除，避免重复显示。Field2d 仍用于二维调试，估计位置直接读取 FusedPose。

检测标签的显示不表示观测已被融合接受；接受结果看 `Vision/<相机>/Decision` 与 `Drive/Vision/<相机>/Decision`。

## 驾驶训练场

1. 在 AdvantageScope 的自定义资产目录中加入 [Field3d_6766TrainingV3](assets/Field3d_6766TrainingV3/) 和 [Robot_6766Training](assets/Robot_6766Training/) 两个完整目录。已有个人资产请保留。也可以把用户资产路径指向本仓库的 [assets](assets/)。重载资产，确认场地列表出现 6766 Training。若曾安装同名旧模型，请先把旧资产文件夹移出搜索目录，重载后应看到[灰色地毯、黄边直坡和透明驾驶站](../../specs/20261221-frc-simulation/report.md#练习场外观对照)，机器人列表里有 6766 Practice。
2. 运行 `./gradlew run -PsimInput=gui` 或 `./gradlew run -PsimInput=ds`。按[人辅助验收](../../docs/guidance/acceptance.md#人辅助验收)设置 0 号驾驶口。导入 [training.json](training.json)，在 **File → Connect to Simulator → NetworkTables (AdvantageKit)** 连接本机。若只看见场地没有车，核对菜单末尾是否有 `(AdvantageKit)`。普通 NetworkTables 保留 `/AdvantageKit` 前缀，与本布局及原始日志的字段路径不同。此布局已按 AdvantageScope 27.0.0-beta-2 更新，也可直接打开本次源日志。
3. [摆场单](../../simulation/fields/practice/README.md)给出各起点。[练习目标](../../src/main/deploy/README.md)由机器人提供，手动可自由开。黄框是本车保险杠的水平投影，青线为启动后生成的整趟参考轨迹。寻路 Auto 运行时按需打开绿色 `FusedPose`、青色 `Pathfinding/TargetPose`，同一时刻比较程序估计、跟随目标和实车模型。
4. 在「车辆与自动」核对本次世界、任务名、结果和退出原因。车辆停了也要看停在哪里。切换或重新启动练习前先手动摆回对应起点，核对车头和目标预览。预览时 `Ready` 可能仍是上一趟的值，要在启动时核对。寻路从当前实测位置出发。
5. 在[车底视图](#怎么看出车架在坡上)检查轮子与梁底。在「速度与打滑」对照车身速度、轮下滑动和抓地。在「电压与负载」看蓝色行走电流和绿色升梯电流是否重叠，右轴橙线是供电电压，底部是保护档位。可参看[同起和错峰的示例波形截图](../../specs/20261221-frc-simulation/report.md#升梯要不要晚一秒)。
6. 运行 [arena-optics](../../docs/reference/verification-scenarios.md#相机装偏与短时失视) 后打开「单镜头遮挡」。黄线、蓝线和绿线分别是左前、右前、后方的可见标签数。底部 Hidden 表示主动遮挡，Precise 表示精定位许可。普通驾驶也记录曝光，但不会主动遮挡。
7. [固定侧撞](../../docs/reference/verification-scenarios.md#固定侧撞)和坡前追撞日志中，红框和内置 KitBot 代表测试车，黄框是本车。实际碰撞看 `Simulation/Arena/ContactPair` 与冲量。单车日志中红框和测试车会消失。

**没有自定义模型时也能看轮廓。** 若导入时提示 `Unknown field FRC:6766 Training`，先用 [historical.json](historical.json)，打开「历年场地」的 3D 页。默认使用 **FRC:Axes** 和内置 KitBot，没装年度场地也能打开。它会读取当前日志里的青色外框、橙色实体、停车框与标签，仍是本次练习场。若日志带有直坡，橙色折线会勾出两端和顶缝。可把第一个平面机器人隐藏，再打开列表末尾的 `GroundTruth3d`，用 KitBot 看抬头。灰色网格边缘不代表墙。打开[实测画面](../../specs/20261221-frc-simulation/report.md#手动开车和无人复测)核对。需要看训练场模型和轮载曲线时，先按第 1 步准备资产再导入 training.json。

**切回无人验收。** 先断开实时观察并结束自己的 SIM。若 `simAcceptance` 提示 5810 无法绑定，按[验收操作](../../docs/guidance/acceptance.md#无人值守-sim)核对进程。即使没有程序监听，上一条连接也可能暂时处于 FIN_WAIT_2 或 TIME_WAIT。等旧连接释放再跑，不必改端口或关掉别人的程序。

切换估计与真值时，打开隐藏的绿色 FusedPose、橙色 OdometryOnly、青色 TargetPose。前两项来自底盘，最后一项由 Auto 和 Back 共用，禁用预览为目标，跟随时为当拍参考。看 `Pathfinding/Name` 和 `Source` 区分目标及入口，`Passed` 表示已过门数。Tags 及其 TagIds 子项可显示固定标签。显示场地上的标签和相机当下看到的标签是两件事。

## 怎么看出车架在坡上

在综合练习场从 (8.5, 7.15) 向东开，或按[过坡场景](../../docs/reference/verification-scenarios.md#冲坡回中和托底)生成一份日志。无需切图，下面几个视图共用一个播放时刻。先在「驾驶训练」选中车刚爬到坡顶的画面，再暂停切换。

| 视图 | 第一眼看什么 |
| --- | --- |
| 驾驶训练 | 蓝色 6766 车的黄色标记朝前，车壳跟随机身抬头或侧倾。黄框仍在地面。开关隐藏的绿色估计车，比较程序认定的车心与实际车心 |
| 坡面与车底 | 从南面看。青色是梁底，黄色是四角底板，橘红色是保险杠，白点是轴心，粉色是这一批次内真实发生过的车底触点。只有接触才画点。左右会重叠，可拖动视角看另一侧 |
| 轮载与托底 | 左轴是四轮法向力，右轴是 13 个部件的竖直支撑力，单位均为 N。0–3 是左、右、前、后梁，4–11 按左前、右前、左后、右后，每角两条。12 是保险杠。若轮载降到零，梁上仍托着车重，车就架住了。先看持续时长，再判断能否靠惯性滑过 |
| 轮速与腾空 | 左轴轮速 rad/s，右轴紫色为质心沿场地 X 的速度，橙色为竖直速度，单位 m/s。下方 `GroundedMask` 的 15 代表四轮都承重，0 代表四轮均无支撑。确认真腾空还要核对车底也没有受力，并满足[连续子步要求](../../specs/20261221-frc-simulation/test-plan.md#直坡与托底) |

车壳和白色虚圈按新轮绘制，白圈只作直径参考。换梁高或轮径后看日志生成的轮轴位置、青黄轮廓、间隙和受力。侧面看到梁与顶缝重合时，先看粉点和 `BodySupportNewtons`，避免透视误判。

## 历年场地

1. 用 `./gradlew run -PsimInput=gui -Pworld=2026` 或打开当年 [arena-field 源日志](../../docs/reference/verification-scenarios.md#历年场地)。导入 [historical.json](historical.json)，先看默认的 **FRC:Axes**。内置 KitBot 和黄框代表本车。报告中也用 1778 展示模型近看接触点。
2. 按 `-Pworld` 或日志 `/Field/LayoutId` 选择左上角 3D 场地。2024 选 2024 Field，2025 选 2025 Field (Welded)，2026 选 2026 Field。三年都用蓝墙方向。更换 AdvantageScope 底图只改变显示，模拟器需在启动时指定年份。
3. 青线是内框，橙线是静态碰撞轮廓，红点是近期接触。随背景显示的球、悬挂件或坡面不参与平面碰撞。日志提供的标签按编号放置。场地列表没有对应年份时保留 Axes，按青线看边界，灰色参考框尺寸固定。回到综合训练场用 training.json。

## 命令行观测

先按[工作区搭建](../../docs/guidance/workspace-setup.md#ascope-cli)确认 CLI 和桌面端可用。从项目根目录启动本次任务的独立会话。`frc-review` 是示例会话名，有并行任务时换一个未占用的名字，并在后续命令中保持一致。

```sh
ascope app start --session frc-review --assets "dashboards/advantagescope/assets" --json
```

选择一个数据源。已运行本机仿真时用 `ascope source sim --mode nt4-akit --session frc-review --json`。回看日志时用 `ascope source open "日志实际路径.wpilog" --session frc-review --json`。对照[日志契约](../../docs/reference/logging.md)选择字段。

```sh
ascope source status --session frc-review --json
ascope snapshot --session frc-review --json
```

确认数据源和索引状态。以电梯场景的 `source.wpilog` 为例，在同一张折线图中显示目标高度、实际高度和请求结果。

```sh
ascope tab add graph --title "电梯高度 (m)" --session frc-review
ascope view bind /RealOutputs/Elevator/Goal --as left --session frc-review
ascope view bind /RealOutputs/Elevator/Position --as left --session frc-review
ascope view bind /RealOutputs/Superstructure/RequestStatus --as discrete --session frc-review
```

用 `ascope time range <开始秒> <结束秒> --absolute --session frc-review` 展示完整动作，用 `ascope time seek <结果秒> --absolute --session frc-review` 选中请求结束时刻。时间取自本次日志。省略 `--absolute` 时按日志起点计秒。

用 `ascope screenshot "目标路径.png" --session frc-review` 截图并打开核对。排查素材留在本机，选入[验收报告](../../docs/guidance/acceptance.md#带图验收报告)的截图放到报告同级 `assets/`，随报告提交。结束时仅用 `ascope app stop --session frc-review` 关闭自己启动的会话。桌面播放只展示已有日志，控制重算走[原生回放](../../docs/guidance/development.md#回放)。

## 机器人 3D 可视化（1778 展示模型）

`dashboards/advantagescope/assets/Robot_1778_2025/`（10 个 GLB + `config.json`，1778-2025 公开简化模型，非 6766 真车尺寸模型）仅供桌面 AdvantageScope 使用，Robot runtime 不消费、不随程序部署。模型源固定 commit `217cfdb6589dd6054423131d7f218d7c9b74bc71`，原许可保留于同目录 `LICENSE.txt`；手臂与 intake 的轮组拆分记录在同目录 `SOURCE.md`。坐标与绑定规则见 [坐标、时间与配置](../../docs/reference/coordinates-config.md) 的「机器人可视化组件坐标」。

1. AdvantageScope 菜单 `Use Custom Assets Folder`，选择 `dashboards/advantagescope/assets` 父目录（含 `Robot_1778_2025/`）。
2. 在 3D Field 中把 `RobotState/Pose/FusedPose` 绑定为机器人 base（带动机身移动）。
3. 把 `RobotState/RobotComponents` 绑到该机器人下面，选择 component（model_0..8）。组件位姿是绝对 robot-relative，AS 以 base 位姿作父变换；base 不进 `RobotState/RobotComponents` 数组。
4. base yaw 转 90° 后组件仍 robot-relative，AS 不二次 field transform；低/高位截图验收电梯随实测高度伸缩。

config 整体 `Rz90*Rx90`（raw Y 向上 → robot 坐标），component `zeroedRotations(x90,z90)`、`zeroedPosition` 全 0；raw GLB 导出原点已内置 pivot，不二次减。默认车固定组件姿态，SubZero 的枢轴与辊自转由关节读数决定。资产轴转只由 config 处理。`disableSimplification` 保留轮组上细小的转动标记。

## SubZero 2025

先按上节装好 `Robot_1778_2025`，确认官方 `FRC:2025 Field (Welded)` 已可选。用 `./gradlew run -PsimInput=gui -Pworld=2025 -PsimRobot=subzero-2025`，或打开[验收](../../docs/reference/verification-scenarios.md#subzero-2025)生成的源日志。手动驾驶时在 SimGUI 把手柄映射到 0 号口，先选联盟和 Teleop，摇杆回中后启动机器人。导入用 AdvantageScope 27.0.0-beta-2 导出的 [subzero.json](subzero.json)，核对两页 3D 的场地和 `1778-2025-demo`。缺少场地资产时先补齐官方场地，再重新导入布局，避免沿用训练场。

- **整车真值**用 `Simulation/GroundTruth3d` 和 `Simulation/Mechanisms/Components`。**定位与机构反馈**用 `RobotState/Pose/FusedPose` 和 `RobotState/RobotComponents`，加 Coral、Algae 场地位姿。两页共用同一个简化模型。电梯或臂尚未复位、设备掉线时，反馈组件和道具暂时为空。
- **轮载与重心**看各轮支撑与质心。**取料与交接**把电梯目标、一级与滑架位置、摆臂和 intake 角度与当前动作、持料、到位状态放在同一时间轴。短时离地要核对连续子步的正间隙和零冲量，不能只看 3D。
- **驾驶**用左杆平移、右杆转向、LB 慢速、左杆按下锁轮、前方按联盟确定，Start 只记录。**赛题**用 X 切换，RT 地面取料，按住 LT 准备，到位按 RB 得分。Back 换侧，不触发寻路。按住 B 保持回收，松开且三机构就绪后才退出。未确认定位或联盟时先查 `Superstructure/Reef/WaitingReason`。
- **Coral** 地面取料时，未检测到料就松开 RT 会退出。挡光并确认持料后再松开，机构继续交接。用 A 从手臂接料、Y 从 intake 接料，方向键上、左、下、右依次选 L4、L3、L2、L1。**Algae** 用 Y 抓取、A 移除，上下选高低，左右选 Processor、Barge。
- **物料开关**默认自动。需要手动造一次卡料时，在 SimGUI 关闭 `sim:material/automatic`。`sim:arm:rollerBlocked/blocked=true` 阻挡臂辊，`sim:intake:linebreak/clear=false` 遮挡光束。撤销后恢复原值。控制侧仍从电流与光束判定，画面不模拟自由落体、抛射或命中。

## 道具可视化（GamePieces 字段）

`GamePieceState` 发布 field-relative `Pose3d[]` 到 `RobotState/GamePieces/<key>`（如 `RobotState/GamePieces/Coral`、`RobotState/GamePieces/Algae`、`RobotState/GamePieces/fuel`）。道具是场地坐标，AS 不做父变换——robot→field 由 Java 侧用 `poseState::getPose` 完成。坐标约定见 [坐标、时间与配置](../../docs/reference/coordinates-config.md) 的「道具可视化坐标」。

1. 在 3D Field 中选官方 field（2025 field 含 Coral/Algae 模型、2026 field 含 Fuel 模型）；同页多类型用 2025 field，同类多件用 2026 field。
2. 在 Poses 区域拖入 `RobotState/GamePieces/<key>` 日志字段（如 `RobotState/GamePieces/Coral`）。
3. 先点该字段左侧的 Edit field configuration 按钮，类型选 Game Piece；然后再次点同一个按钮，在菜单顶部选 Coral/Algae/Fuel 变体名称，选择即生效。key 不自动匹配模型，需手动选 Variant。
4. 多类型并存时为每个 key 重复拖入并选不同 Variant（如 Coral→Coral、Algae→Algae）。
5. 空数组自动清除该 key 的道具显示（清残影）；无 source 的 key 不输出任何字段。

前文三维识别线步骤使用相同前缀：源日志 `/RealOutputs/RobotState/GamePieces/<key>`，重算日志 `/ReplayOutputs/RobotState/GamePieces/<key>`（完整 NT 增加 `/AdvantageKit` 前缀）。
