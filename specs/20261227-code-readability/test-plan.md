# 怎样确认改后还读得懂、跑得对

Full r14 · [需求](spec.md) · [目录](plan.md) · [执行记录](tasks.md) · [实际结果和未覆盖项](report.md)

这份清单列出复查判据。r10 的固定路线、训练协议和实车入口处置可查[当时的逐项清单](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/test-plan.md)。本轮只调整受影响的入口与判据，保持真实的运动、故障、时限和回放约束。

## 场边走读

FR-1、2、3、7。先从目录回答问题，读到足够判断就停。记录打开的生产文件、回到原定义的次数、首次定位时间与误判。若没有新队员拿同一组问题盲读，只报告静态路径。

| 队员要做的事 | 最短读法 | 应能说清的边界 |
| --- | --- | --- |
| 判断这拍应等、走还是停 | `PathfindToPose.run → awaitRoute → follow → onExit` | 只在 `follow` 发速度。等路、停车段、结束与调度取消各有明确落点 |
| 改一段限速 | [Choreo 区间](examples/TrajectoryGenerator.md) | 速度上限和反馈增益不同。无需读搜索细节或接入另一个控制器 |
| 新增目标或机构联动 | [Auto](examples/PracticeAuto.md) 与[过门事件](examples/GateEvents.md) | 给出点或门序，复用执行与跟随。机构请求归赛季 Auto，库不引用机构、机器人的地图或调度器 |
| 查定位不足 | `DrivePoseEstimator.update` 与 `FieldPoseConfirmation` | 区分采样过期、相机未确认和实际设备故障。不能用物理真值替换视觉 |
| 查两个闭环输出 | `DriveAssembly` 与 `DriveIOPhoenix` | 两车与 SIM 的驱动、转向均为 Voltage。保留原电压 FOC 及真实故障处理 |

用 `jdeps` 复核编译后的 `pathplanning`，检查其指向 `frc.robot` 的依赖全部在库内。对照[文件表](plan.md#文件预算和命名)看是否只把判断搬到新文件。超出 250 行时先问拆开后读者需要多记住什么。

## 把同一张地图平移一次

FR-7。复用 [RoutePlannerTest](../../src/test/java/frc/robot/pathplanning/planner/RoutePlannerTest.java#L298) 的非默认目标，把网格、起点和目标整体平移 (−16.125, −3.125) m。保持格号不变，把输出移回原坐标。比较时长与进度 0、0.5、1 的位置、航向、场地速度和角速度，容差均为 1e−6。无需增加一个赛季。

## 逐拍对照

FR-3、4、5。使用现有命令、规划、跟随、装配和配电测试。时间来自注入时钟，实际耗时独立记录。内部诊断枚举不再作为通过条件。

| 输入或边界 | 检查真实输出 |
| --- | --- |
| 预览、重选、取消后再启动 | 预览不提交搜索、动作或速度。新一趟从实测位置和新参数开始，门进度从零开始，旧候选不能驱动车辆 |
| 起点、站点与接管 | 运动中、布局不符、非法几何、精定位不足时不能发车。练习 Auto 保留驾驶站、FMS、急停限制。Back 松开、断连或人工接管退出，恢复后需重新按下 |
| Nearby、Live | 单点距目标 ≤0.40 m 仍要检查整条短线和角点。超过阈值等待异步候选，无合格路线时不得直冲。区分[短程场景与近点算法](research.md#短程摆位和近点是两个条件) |
| 等路与建段 | 失效、取消优先于当拍候选。检查同格旧起点、漂移、候选重取与一次刷新。等待 1 s、连续纠偏 2 s、整趟 14 s 的约束不因重试被绕过。过大跟偏和障碍停车 |
| Segment | 保留门序、方向、分段限速、角度展开、样本预算和最终停稳。六圈不能被归一化成零圈。实测过门后才通知，跨停车段不重复。提前取消不提交机构请求 |
| 配电与调车 | [保护更新](examples/PowerManager.md)保留原阈值、滞回、发布时点。检查电压控制、限流、复位、断连、反馈和两项 SysId 取消后的停车 |
| 回放 | 仅恢复记录输入，用同一时刻重算姿态、健康、精度、执行、实际增益、轮组与轮力。调度事件按数组原顺序比较，忽略 JSON 对象键序。单列耗时、缺失时刻与数值差异 |

## 固定路线退役清单

FR-6。去掉固定训练菜单、已求解轨迹、固定跟随器、旧预热与专用调参协议，以及只检查这些入口的测试和脚本。保留 Choreo 编辑点、实时三桩、通用 Tunable、独立调车与物理场。查[当时的逐文件清单](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/test-plan.md#固定路线退役清单)和这版的[打包入口](examples/DriveResponse.md)。检查 jar 和每种场地的部署目录，无菜单别名、假定 SIM 的实车路径或过期资产。

## 训练菜单迁移

FR-4、5、6。启动与重连分别读取 `DriverStationSim.getOpModeOptions()`。完整训练场有两个原生 Auto，短程、2024、2025、2026 各一个。始终保留一个 Teleop 和 12 个独立 Utility。核对模式、ID 与名称，排除旧 Utility ID。实际启动两项 Auto、按 Back、切回人工驾驶和同进程重启。见[菜单取证](report.md#驾驶站菜单)。

## 借用了固定轨迹的验收

FR-5、6。在[原 41 项场景](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/test-plan.md#借用了固定轨迹的验收)里撤掉 11 项纯固定、专用调参或依赖原穿门行为的场景。本版保留 30 项，`pathfind-auto`、`pathfind-season-auto` 改用真正的 Auto。以 [SimScenario](../../src/simtest/java/frc/robot/SimScenario.java) 为准。

- `restart` 在同一进程中断三桩，人工归位，重新精定位再启动。第二趟要重新计门、完成六圈并停车。保存失败和成功两类日志。
- `arena-vision` 用前进、回中、倒车、回中验证运动中的融合。`arena-power-cycle` 在切换驾驶时核供电及物理状态。两者不依赖已删除的固定终点。
- 原 `arena-obstacle` 强制穿过 1.20 m 宽的门，实时规划按约 1.27 m 的外接直径绕行。保留实测与参考验障、禁行起点、接触物理和超时。原固定轨迹撞墙的断言随该行为退役。

## 试调验收

FR-8。按[原生调参](examples/TunableDouble.md)只选三桩，向现有 NT 键写值，人从原菜单启动。核关闭、重选、键冲突、默认值、非正或非有限值。已启动的一趟保持同一组值，跨停车段不重读。首个有效参考起从 `Pathfinding/KpXy` 和 `KpHeading` 核实跟随器实际采用值。

比较 (5, 5)、单项变化、(5.5, 4.5) 和回退。坏值必须在发车前拦下，标准成功场景在这个反例中应报告失败。不得设置 ±5% 或一次一项的限制。记录哪些输入来自测试，哪些真正通过 NT 写入并跑过整车，见[在线调参与回退](report.md#在线调参与回退)。

## 实车调试

FR-9。按[设备与实车入口检查](examples/DriveResponse.md)对照两车与 SIM 的装配、短程、轮径、响应和故障路径。桌面检查无法验证 CAN 配置、物理制动、轮径或相机标定。本次不操作实车。

## 测试和文档目录对照

[本轮普通测试及整车场景](plan.md#受影响的普通测试与夹具)列出每个改动和行数。[历史去向](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/test-plan.md#测试和文档目录对照)仅记录 r10。操作以[当前标准场景](../../docs/reference/verification-scenarios.md#动态寻路)为准。

## 获批后的运行顺序

JDK 25，先跑构建与普通测试，再逐项独占仿真端口，保留源日志再回放。下列命令供复现。实际执行的矩阵和额外参数见[报告](report.md)。

```sh
./gradlew build spotlessCheck :simChecks -PtestTier=withSpecial :simtestClasses :stageDeploy
./gradlew simAcceptance -Pscenario=pathfind-menu -PsimWorld=practice
./gradlew simAcceptance -Pscenario=pathfind-auto -Dfrc.sim.pose=5,4,0
./gradlew simAcceptance -Pscenario=pathfind-auto -Pcourse=pathfind-short
./gradlew simAcceptance -Pscenario=pathfind-season-auto -PsimWorld=2025 -Dfrc.sim.pose=2.25,4.05,0
./gradlew simAcceptance -Pscenario=pathfind-teleop -Dfrc.sim.pose=9.8,4,0
./gradlew simAcceptance -Pscenario=pathfind-cancel -Dfrc.sim.pose=5,4,0
./gradlew simAcceptance -Pscenario=pathfind-three-post -PsimWorld=practice -Dfrc.sim.pose=1.20,4.00,0
./gradlew simAcceptance -Pscenario=restart -PsimWorld=practice
./gradlew simAcceptance -Pscenario=drive-response-reverse
```

## 底盘与定位复查

r14 获批后把本轮 r13 的同输入结果当基线，复核输入到轮力的全链。真实硬件、实车精度和额定参数不在本轮验证范围。

- 设备走原有 `DriveIOSimTest`、`DriveControlTest` 和配电检查。A/B 仍用本车四角，电压配置读回失败不得进入响应试验，故障或断连停车，复位锁存。撤合成的批准电流矩阵。非电压旧选项明确终止，正常电压、转向响应、前进和后退各用原场景。
- 估计与确认走 `DrivePoseEstimatorTest`、`FieldPoseConfirmationTest`、`DriveStatePublishTest`、`PoseStateTest` 及现有视觉套件。检查跨 ±π 的历史航向、同曝光多相机冲突、坏样本、0.1 s 失效、0.5 s 长缺口、重置前在途帧、辅助解不能单独解锁。多标签 5 帧/0.30 s、优质单标签 15 帧/0.80 s 各自累计，最大间隔 0.12 s。
- 路径依赖精定位，复核 Auto、Back、六圈、取消、同进程重启和四场双入口，另看视觉场景和实测真值。用相同输入核对融合位姿、健康/精确、接受数和轮组指令，再以新建日志做同版 REPLAY。保留失败与原因，不调门槛。
