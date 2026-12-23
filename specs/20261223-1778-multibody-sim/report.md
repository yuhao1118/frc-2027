# 1778 SubZero 2025 整车仿真验收

2026-12-23 · [r4 需求](spec.md) · [代码入口](plan.md) · [试验条件](test-plan.md) · [原车资料](research.md) · [质量与传动](../../simulation/robots/subzero-2025/README.md)

## 升高会改变制动时的轮载吗

会。用同样的四轮制动输入，电梯从 0.200 m 升到 1.397 m 后，前轴多承受约 **64.6 N**，最轻轮仍有约 **64.7 N**。静止时把手臂摆到另一侧，最轻轮从左前换到右前。可以用这辆车查机构姿态怎样影响底盘，不能据此给实车定防翻速度。

本车复用 6766 的控制、轮位和传动，采用 1778 的机构与相机布局，按总成估算 63.5 kg。主线的 46.2 kg 和独立电梯没有重复叠加。底盘、两级滑轨、摆臂和翻转共用一个世界。显示仍用原九组件。辊模拟负载和传感器，持料不加质量，得分只表示控制动作完成。没有下载原 CAD、自动转换装配、增加独立车模或模拟物料飞行。

## 机械对照 · T1–T4

测试入口是 [SubzeroModelTest](../../src/test/java/frc/sim/subzero/SubzeroModelTest.java) 及 [ArticulatedBodyTest](../../simulation/src/test/java/org/frcsim/physics/ArticulatedBodyTest.java)。固定步长直接推世界，独立核对各组质量、滑架位移、虚功、重力和支撑。每一静态姿态先稳定 0.5 s，再取 0.5 s 均值。三个高度分别检查 180°、+130°、−130°。质心分量在 2 mm 内，合力与力矩残差分别小于 1% mg 和 1% mg×轴距。

| 滑架高 m | 臂角 | 质心 Y / Z mm | FL / FR / BL / BR 均载 N |
| --- | --- | --- | --- |
| 0.200 | 180° | 0 / 295.1 | 154.36 / 154.36 / 157.10 / 157.10 |
| 1.100 | +130° | −18.85 / 413.9 | 144.82 / 163.91 / 147.17 / 167.03 |
| 1.100 | −130° | +18.85 / 413.9 | 163.91 / 144.82 / 167.03 / 147.17 |
| 1.397 | 180° | 0 / 464.5 | 154.36 / 154.36 / 157.10 / 157.10 |

居中垂直升降时静态支撑约 622.94 N，升高本身不改变水平投影。左右摆臂分别急停，按运动方向统一符号后两侧轮载差由 +124.7 变为 −216.9 N。

**制动试验**从约 2.66 m/s 开始，四轮各施加 3.2 N·m 反向转矩，抓地系数 1.2，实测减速度约 3.71 m/s²。下表记录相对静止的前轴载荷增量。简式 `m a Δh / 轴距` 给出约 66.3 N，和两次制动差值接近。1 ms 和 0.5 ms 下均未离地，峰值变化小于 0.1%。输入为力学夹具的轴端转矩，另用真实 Phoenix 控制链检查整车。

| 步长 | 低 / 高位平均转移 N | 低 / 高位峰值 N | 低 / 高位最轻轮 N |
| --- | --- | --- | --- |
| 1 ms | 111.81 / 176.45 | 111.87 / 176.73 | 98.29 / 64.69 |
| 0.5 ms | 111.80 / 176.31 | 111.84 / 176.57 | 98.28 / 64.76 |

**对估算的敏感性**。一级与滑架之间转移 1 kg、电池上下移动 70 mm，各自保持总重。臂端增减 0.6 kg 时总重改变。六个单项和两个组合都保持相同趋势，均无离地。最值得实测的是随滑架全程运动的质量和末端配重。

| 参数变化 | 高低质心差 mm | 低 / 高位载荷转移 N | 低 / 高位最轻轮 N |
| --- | --- | --- | --- |
| 滑架 −1 / +1 kg | 160 / 179 | 113.12 → 174.17、110.49 → 178.72 | 97.80 → 66.08、98.77 → 63.31 |
| 末端 −0.6 / +0.6 kg | 160 / 179 | 109.30 → 170.15、114.27 → 182.63 | 99.27 → 67.64、97.32 → 61.79 |
| 电池 −70 / +70 mm | 170 / 170 | 109.16 → 173.80、114.45 → 179.09 | 99.66 → 66.07、96.91 → 63.31 |
| 同向下界 / 上界 | 150 / 189 | 107.96 → 165.19、115.59 → 187.51 | 100.17 → 70.42、96.43 → 59.05 |

**压力试验**将制动力矩增至 12 N·m。抓地 0.18 时滑速约 23.2 m/s，未离地。抓地 1.7 时同轮连续失载且正间隙最大约 8.36 mm，卸力后恢复支撑。半步复测分类一致。倾覆另用越过支撑边的夹具，核对机身上方向反转及上框触地。压力输入故意超出正常驾驶，不用于预测实车极限。

**几何和绑定**。2 mm 截面探针对照表见[车型说明](../../simulation/robots/subzero-2025/README.md#传动和接触)。门宽 896 / 904 mm 分别拒绝和允许摆入。护垫角保守取方角，近地实体不覆盖 Reef 高位枝杈。纯底盘和带从动滑轨的车两种次序都通过。重名、错父体、错误驱动、越界、接触溢出、关闭与重建均有反例。地面支撑、外部碰撞和同车部件接触分开检查。

## 设备和比赛控制 · T5、T6、T9

传感器输入经过主线调度和唯一根图，Phoenix 完成闭环。物理端读转矩电流，以安装方向合成轴端力，再把运动反馈给设备。保护读取供电电流，电池按实装的 15 台电机及辅助负载结算。保护优先于上升意图。臂和 intake 各档暂用本机基线，未标定分档值。

| 部件 | 接线或动作 | 证据和边界 |
| --- | --- | --- |
| 底盘 | 四组行走、转向、CANcoder 和 Pigeon 仍取 Combat A | 保留 main 的采样、估计和重置。`MotorDirectionTest` 覆盖极性和反装，`PhoenixSwerveTest` 另验倾斜姿态 |
| 电梯 | TalonFX 13 / 14，4∶1，卷筒半径 19.05 mm | `ElevatorResetTest` 从 0.60 m、原始读数加 0.30 m 开始，触底复位并升至 1.10 m。逐台置零输出，另一台正反向各 1.5 V，检查力向和电流。另测回零超时与净空 |
| 臂 | 枢轴 15、辊 16、CANcoder 20，减速 67.5、编码器比 2.2222 | ±π 分支、偏移、电流双向去抖和清料。±350° 沿用训练范围，越过 ±290° 诊断。公开线束说明与代码有差异 |
| intake | 翻转 17、辊 18 / 19、DIO 1 低有效 | 翻转 0–126°，底轴锁止。检测后松 RT 仍交接，手动未挡光不会成功 |
| 供电 | 0–7 轮组，8–9 电梯，10–14 臂和 intake，15 辅助 | 单支路、满载、缺测、负值和保护覆盖有普通测试。采用 Kraken X60 FOC 电机模型，未核实每台实物型号 |

单电机停输出与通信中断分开取证。把 Phoenix 信号频率设为 0 Hz 仍得到新样本，不能作为拔掉 CAN 的证据。通信异常按 IO 连接和缺测输入注入，检查整组停机、故障锁定和重新请求。未实测物理断线。

早期转运场景报出臂端与 intake 干涉。按简化模型的轴心用圆柱替代辊的长方体包络，下降前保持 0.9144 m 预交接目标，等待 intake 进入收起容差后才下到 0.84455 m。正常路径未再互撞，故意在 0.75 m 重叠的夹具仍能报出接触部件。

`SuperstructureTest` 覆盖 UPPER / LOWER 的成功、替换、撤回、故障和三机构到位复核，覆盖禁用、持料、卡料、L1 回送、L2/L3、Processor 及锁侧。B 持续按下时保持回收，停机或故障丢弃待提交模式。`subzero-handoff` 以驾驶站按键完成蓝方提前取消、交接、左侧 L4、Algae 和 Barge，再次持料后换红方、右侧得分、手动无挡光和手柄断开。两段分别核对根图启动、取消和停车。开发期额外长路径 `5726d1be` 跑过 L1–L4、反向转运、地面 Algae 和 Processor，作为旁证，日常验收保留短路径。

## 四机融合 · T9、T10

[相机清单](../../src/main/java/frc/robot/subsystems/vision/VisionConfig.java) 使用 [1778 四个原始安装位](research.md#四机外参与主线能力)。前排 X = −12.552 mm，Y = ±319.809 mm，偏航 ±70°。后排 X = −81.165 mm，Y = ±322.330 mm，偏航 ±125°。左侧为正。四台 Z = 191.168 mm，俯仰 −20°。左右后端为本次试验选择，未用简化外观反推相机位置。

**普通对照**使用理想里程计和同一 2025 Welded 路径，沿 Y = 2 m 从 X = 2 m 向 15.4 m 行进。各机位固定种子，保留后端本身的成像和帧率。1.6–2.6 s 断开左侧读端，右侧仍交付，里程计正常时已确认的定位保持。恢复只计重连后新曝光。PV 表示 PhotonVision，LL 表示 Limelight。误差和年龄均为中位数 / P95。

| 左 / 右 | 首次确认 / 恢复后交付 s | 平移 mm | 航向 ° | 有效帧数，左前 / 右前 / 左后 / 右后 |
| --- | --- | --- | --- | --- |
| PV / LL | 0.11 / 0.09 | 3.7 / 11.8 | 0.034 / 0.074 | 122 / 327 / 127 / 575 |
| LL / PV | 0.03 / 0.02 | 5.7 / 11.0 | 0.048 / 0.311 | 544 / 60 / 620 / 103 |
| PV / PV | 0.11 / 0.09 | 0.5 / 1.3 | 0.008 / 0.049 | 122 / 60 / 127 / 103 |
| LL / LL | 0.03 / 0.02 | 5.9 / 12.9 | 0.022 / 0.074 | 544 / 327 / 620 / 575 |

PV 各机位年龄均为 60 / 60 ms。LL 同序为 23.39 / 30.13、23.31 / 30.58、23.20 / 30.63、23.17 / 30.82 ms。**混合布局通过了融合检查，在这条路径上未提高精度**。换侧后年龄仍随厂商，帧数同时受厂商和视野影响。左右换侧时航向 P95 上升，单条理想里程计路线不足以据此改权重或判断实机优劣。

**整车试验** `subzero-vision e2594c4c` 实际平移 1.982 m、转动 179.5°。活动开始时已确认，不能把 0 s 解读为冷启动延迟。双侧同拍 148 次，平移 6.6 / 29.1 mm，航向 0.301 / 1.005°。

| 机位 | 后端 | 有效 / 明确融合 | 交付年龄 ms |
| --- | --- | --- | --- |
| 左前 | PV | 93 / 93 | 59.0 / 59.3 |
| 右前 | LL | 313 / 313 | 23.3 / 29.5 |
| 左后 | PV | 90 / 89 | 59.1 / 59.4 |
| 右后 | LL | 408 / 407 | 22.5 / 29.4 |

实际融合以 Drive 逐相机决定为准。已有 `VisionTest`、`FieldPoseConfirmationTest`、`DrivePoseEstimatorTest` 等覆盖跨机位、同曝光冲突、延迟、重置及断样。`ReefGeometryTest` 和根图测试覆盖未知联盟、定位未确认时等待以及短时缺样不跳边。主线 `arena-optics blind` 与 `arena-vision offset` 保留，后者最终候选沿途平移 P95 为 19.9 mm。

最终候选高位制动期间按日志对齐 Pigeon 的 97 个航向样本，最大偏差 0.013°。左前、左后各有 15 次曝光可与机身投影对照，最大偏差 8.7 mm / 0.006°。Limelight 没有同样的逐曝光投影诊断，按帧、时刻和融合判定核查。未用真值补造设备读数。

## 启动与默认车 · T0

本次在 Mac arm64 上用项目 JDK 25 和已有的桌面依赖执行。任务分支 `codex/1778-multibody-sim` 从远端 main `f994f93` 开始，参照赛题分支 `6cb0b2d` 逐项迁移。没有合并旧分支、改动生成常量或重解自动路线。文档 PR #20 仍留有 Drive 重置会移动仿真车的旧说明，本次已修正。`resetPose` 只重置估计并即时发布，物理世界和在途曝光继续运行。

- `arena-field a253c527` 只指定 `-PsimWorld=2025`。日志中 `Field/LayoutId` 为 `sim-FRC_2025_REEFSCAPE_WELDED`，`Robot/Variant/Id` 与物理车型均为 `combat-a`，相机为 front-left、front-right、rear。
- 选新车同时指定 `-PsimRobot=subzero-2025 -PsimWorld=2025`。未知车型、未指定 2025 的新车和回放混入车型参数三次均按预期在启动前拒绝。`DriverIOGamepadTest` 检查同一输入在两种布局的互斥含义。`RobotContainerTest` 复测默认绑定、断连与禁用。新车接线另由整车场景覆盖。
- 解包核对 `build/libs/frc-2027.jar` 的 496 项，没有桌面物理类、原生动态库和模拟服务注册。机器人程序仍按队号装配实车。没有在 roboRIO 上运行。

`./gradlew --offline build :simulation:check simChecks simScenarios` 完成。机器人 411 项、物理库 81 项和驾驶站脚本 6 项，共 498 项，无失败或跳过。最后一轮机器人测试重新执行，其余两组取缓存后另用 `:simulation:test --rerun simChecks --rerun spotlessCheck` 重跑。两条命令分别约 108 s 和 38 s。`simScenarios` 只列入口。下列结果来自各自单独启动的 `simAcceptance`。

| 默认车场景 | 运行号 | 观测 |
| --- | --- | --- |
| elevator | 65c9e396 | 原训练电梯回零及动作通过 |
| example | 61703477 | 原自动流程结束和停车通过 |
| teleop | 93f1dc99 | 练习手柄和驾驶通过 |
| arena-optics blind | 9a12b1e4 | 遮挡期间三机分别判读 |
| arena-vision offset | 83eb6eb2 | 停车最大位置误差 16.3 mm，错误许可 0 s |
| arena-ramp push | cff36117 | 22.090 s 追撞，最长腾空 176 ms，23.238 s 恢复四轮接地 |

**默认车在追撞后仍有定位风险。** 最后一个场景通过了原有碰撞和飞行检查。峰值定位误差 0.802 m，在偏差大于 0.10 m 时仍有精定位许可共 1.320 s，落地后稳定回到 0.03 m 用时 1.575 s。[原主线报告](../20261221-frc-simulation/report.md)已有相同现象。本次沿用主线融合，精定位标志无法保证撞击瞬间的实际误差。

## 交接和受力 · T4–T7

以下为 `subzero-load be01d569` 一次运行的原始日志。图上时间为日志绝对秒，活动段 678180.974–678188.890 s。用 [subzero.json](../../dashboards/advantagescope/subzero.json) 的两个 3D 页分别读取物理状态和设备反馈。两页用同一个 `Robot_1778_2025` 简化资产。所有截图来自本次 AdvantageScope 桌面会话，数值另从 WPILOG 读取。

![回零后电梯低位与竖直臂](assets/low.png)

678182.533928 s，预期滑架接近底部、臂朝上。滑架真值 0.062 mm，传感器 0 mm。整车质心高 266.8 mm。

![地面取料时的 intake 和侧向摆臂](assets/intake.png)

678183.364623 s，取料目标 126°，翻转轴达到 125.62°，随后峰值 125.97°。此图与下方侧摆图为了看清转轴改用另一观察角度。图中场地自带的物件仅是外观。

![交接期间的滑架、手臂与收起的 intake](assets/handoff.png)

678184.433586 s，交接目标 0.84455 m，实测真值 0.84588 m，臂距下垂零点 0.12°，intake 已收起。Ready 为真。持料与清料仍要看后续电流和挡光时序。

![滑架升起且手臂侧摆](assets/swing.png)

678185.772596 s，准备 L4，预期电梯接近高位而手臂仍在转动。滑架真值 1.38109 m，臂 115.73°。这一阶段出现短暂失载。按 7915 个 1 ms 子步分别检查每只轮无载且间隙大于 0.1 mm 的连续时间，FL / FR / BL / BR 最长分别为 98 / 4 / 99 / 4 ms。最大间隙 0.887 mm，全程最大横滚 0.085°、俯仰 0.001°。到达 L4 准备位后制动段四轮都有支撑。

![高位制动时的真值](assets/high.png)

![同一时刻依照传感器重算的位姿与挂点](assets/feedback.png)

同为 678187.011227 s，目标 1.381125 m，滑架真值 1.382407 m，反馈 1.382392 m。臂角相差 0.28°。两图用相同的组件编号，估计车身只含平面位姿，持料图层只在反馈侧绘制。

![升降、转臂、持料和到位时序](assets/motion.png)

678180.974–678187.711 s，预期完成回零、地面取料、转运和 L4 准备。交接在 678184.364 s 到位，L4 准备在 678186.434 s 到位，随后保持至松开。`subzero-handoff c70e6639` 另验 19.999 s 和 6.465 s 两段驾驶，换站位不搬车，不清电池状态。

![高位制动时的前后轮载和质心](assets/loads.png)

678185.283–678187.711 s，预期升高后急刹时前轮增载。质心由回零时 0.26676 m 升至 0.46123 m，高位峰速 1.966 m/s。678187.011227 s 前轴合计 553.83 N，后轴 69.55 N。此处是整车驾驶的峰值。上文 64.6 N 取自固定初速和制动力的高低位对照，不能直接用这张图计算。

## 组件误差与回放 · T7

在低位、伸出、交接、摆臂、高位以及侧撞后转舵的选定时刻，分别从两页读取到一辆 `1778-2025-demo` 和 9 个组件。未回零、臂未完成校准时不发布估计组件。独立用 WPILOG 的关节与转角按[组件参考点](../../docs/reference/coordinates-config.md)重算平移和四元数。物理侧用两条 slide 的实际位置，反馈侧用位置读数推算一级高度。比较所有已发布的非空更新，含负载场景真值 790 帧、反馈 321 帧和侧撞场景 6102 / 2982 帧。两侧各自的最大误差均小于 0.001 mm 和 0.00001°，满足 2 mm、1° 的**映射**判据。这不表示传感器总能跟上运动，也不证明 CAD 精度。

例如 678185.772596 s 快速摆臂时，真值 2.01990 rad，反馈 1.93742 rad。角差 4.73° 对应臂端约 44.0 mm。按设备时钟在附近单调段插值，反馈值相当于 10.12 ms 前的姿态，前后 0.2 s 内的 40 个样本中位为 5.73 ms，范围 0.33–11.13 ms。此处是等效滞后，包含采样保持与量化，不能按图形误差修正轴心。

### 新车与默认车

三个新车 SIM 源各自设置 `AKIT_LOG_PATH` 执行原生 `./gradlew --offline run`。用 `scripts/wpilog_query.py replay-compare` 逐时刻比较，再解析 `Scheduler/Events` 的 JSON。数组顺序、事件时间和字段值均保留。请求、锁侧与等待、动作、持料、Ready、设备控制输出、位姿、各相机决策和传感器重算的组件均一致，业务字段没有单边时间点。

| 源场景 | 逐项直接一致 / 可配对 | 控制台不同 / 比较，单边时间点 | 事件文本次序不同 / 时间点 | 解析后相同事件 |
| --- | --- | --- | --- | --- |
| handoff c70e6639 | 142 / 144 | 2 / 10，60 | 38 / 76 | 88 / 88 |
| vision e2594c4c | 143 / 145 | 2 / 7，9 | 3 / 7 | 10 / 10 |
| load be01d569 | 143 / 145 | 2 / 7，17 | 9 / 19 | 22 / 22 |

前两份各有 233 项只在一侧出现，含 223 项仿真观测、8 项驾驶站与 Photon 提醒、2 项日志接收器计时。负载日志额外有 16 项逐步物理量，合计 249 项。仅在原始 SIM 看求解与接触。在交接回放另外打开 JVM 的 `library`、`class+init` 日志，能看到 Robot 和 RobotContainer 初始化，未加载 frcsim 或 MuJoCo 动态库，未初始化限流写入器或物理世界。

- **同输入对照。** 把默认车的 elevator、teleop、example、arena-vision 四份新日志交给未改动的 main `f994f93` 离线重算。分别有 109、116、126、125 组可比较输出，控制与估计均一致。解析后共 108 个调度事件一致。每份的 224 个单边项包括 213 项 SIM 观测、8 项提醒、2 项接收计时和本次新增的 `ComponentsAvailable`。另用精简联动前的三份输入 `689c6925`、`66a89c35`、`921e4946` 跑最终代码，120 个事件及业务输出也一致。
- **缺车型键的主线。** `1b3b6de` 的电梯与手动日志无车型、无场地键，均按默认车回放。直接一致 107 / 109、114 / 116，差异限于控制台和事件文本，解析后各 32 个事件相同。各 13 个单边项为两项仿真真值、8 项提醒、2 项接收计时和新组件有效位。
- **更老的视觉格式。** `59b67ff` 的旧主线源仍用 `Vision/Frames/Frames`。当前读端期待 `Measurements`，虽然能启动，287 次视觉决策只剩初始空值。用 `59b67ff` 的干净源码重跑，287 次决策和 32 个调度事件均恢复。不能把更早的视觉格式列为当前代码可等价重算。
- **旧三机构车。** 12 月 7 日 `r7-coral` 没有车型和场地标记。新代码在首次调度前明确拒绝。Gradle 返回值仍为 0，须看 `Program Crash` 和实际输出。在临时目录从本机记录的赛题工作树版本 `72f68bc` 导出源码离线重跑，142 / 143 组逐项相同，只有控制台不同，4 个事件一致。10 个单边项为仿真、视觉模拟、提醒和接收计时。这里用当时版本复核历史样本，赛题迁移参照的是后来的 `6cb0b2d`。

## 持续运行与双车侧撞 · T8

最终候选的单车 `b1a91b4e` 和双车 `7c3221f8` 均有四机、驾驶和机构动作。物理活动时间 60.754 / 61.043 s。单车超过 1 m/s 的样本有 5391 个。两次活动中物理与电池 RunValid 均为真，丢时和溢出增量均为零。仍检查 30° 姿态、穿入、对手供电和禁用撤力。

![双车侧撞时刻](assets/impact.png)

`subzero-impact 7c3221f8`，678313.350065 s，预期对手在启动 4.5 s 内撞到静止本车。首撞为第 2.630 s，累计法向冲量 153.862 N·s。用 KitBot 显示对手。接触看物理记录，不能从简化车壳的距离推断。按同拍真值对照融合位置，全程峰差 75.6 mm，出现在碰后约 0.11 s。

![撞后横移的转舵角与车身四元数](assets/steer.png)

同一运行 678313.0–678319.8 s。临时图页左轴为四舵角，右轴为车身四元数 x / y。首撞后启动横移，在 678319.150438 s，四角为 −1.577、−1.577、−1.577、+1.560 rad，均接近横向。用四元数计算车身上方向与场地竖直方向夹角约 0.030°。此时两页各有九组件。原模型没有独立舵轮动画，转向要查 `Simulation/Physics/Azimuth`，不靠车壳判读。

下表按每次实际回调展开数组，单位 ms。Batch 从开始读设备到写反馈结束，不能把各段分位数相加。5 ms 用于判断单批预算，10 ms 用于统计主循环。超预算后仍能补算的批次与丢弃物理时间分开记录。

| 运行 | 项目 | 批数 | P95 | P99 | 超 5 ms | 最长 |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 单车 | Solve | 12140 | 0.649 | 0.801 | 1 | 5.917 |
| 单车 | Native | 12140 | 0.543 | 0.671 | 1 | 5.244 |
| 单车 | Batch | 12140 | 0.702 | 0.886 | 1 | 6.076 |
| 双车 | Solve | 12183 | 1.276 | 1.688 | 7 | 9.333 |
| 双车 | Native | 12183 | 1.043 | 1.423 | 4 | 9.169 |
| 双车 | Batch | 12183 | 1.337 | 1.754 | 8 | 9.990 |

| 运行 | 设备快照年龄 P95 / P99 / 最大 ms | 主循环 P95 / 最大 ms | 超 10 ms 帧数 |
| --- | --- | --- | ---: |
| 单车 | 7.149 / 7.907 / 15.904 | 2.406 / 21.756 | 3 |
| 双车 | 5.260 / 5.842 / 16.174 | 2.398 / 19.520 | 2 |

### 可重复性和失败记录

| 轮次 | 交接 | 双车 |
| --- | --- | --- |
| 精简联动前的第一轮完整验收 | ea45a726 丢 36 ms，失败 | aa83ba5f 丢 307 ms，失败 |
| 额外打印 JVM 暂停 | dc835d2d 通过 | 766bdd8b 通过，首撞 2.632 s |
| 恢复原启动参数 | 689c6925 通过 | d5e4b179 通过，首撞 2.635 s |
| 精简后从默认场景起连续复测 | c70e6639 通过 | 7c3221f8 通过，首撞 2.630 s |

首次交接失败附近，设备回调间隔 55.865 ms，同时出现过期状态信号。双车失败时主循环曾达 274.6 ms，设备读取峰值约 170 ms，求解峰值约 40.4 ms。诊断复测没有重现该量级的 JVM 暂停，无法反推首次原因。没有放宽丢时、限位或接触判据。最终一轮符合约定，仍不保证桌面环境每次都能实时运行。

## 日常怎么验收

[命令清单](test-plan.md#命令和取证)按场景单独执行。本次使用本机依赖缓存，命令均加 `--offline --console=plain`，保持默认相机视频配置。十一场实际墙钟 272.8 s。其中默认六场 76.0 s，负载、交接、视觉分别 13.4、32.8、11.7 s，单车与双车长测合计 138.8 s。三次新车回放的 Gradle 命令合计约 6.1 s，不含日志比对、构建和截图。这里只报告本机本次耗时。

改联动先跑 `SuperstructureTest` 和 `MechanismKinematicsTest`，再用交接或负载场景。改重量先看 `SubzeroModelTest`。改相机先跑 `MixedVisionTest`，再跑混接整车。只调整显示时可复用同一输入检查布局。长测留给物理、线程和最终集成变化。

手动体验用 `./gradlew run -PsimInput=gui -PsimRobot=subzero-2025 -PsimWorld=2025`。核对 `build.gradle` 中的 GUI 选择、`gradle/simtest.gradle` 的启动参数与 `WorldOptions` 的配对校验，Gradle `--dry-run` 通过。没有人工操纵真手柄。不要把只选车型和场地的无输入启动当作手动驾驶。

## 完成复核

| 维度 | 结论 |
| --- | --- |
| 需求完整性 | FR-01–04 对应重量、载荷、设备及保护。FR-05–06 对应赛题、持料、九组件和回放。FR-07–09 对应车型隔离、定位与混合视觉。T0–T10 按批准的桌面范围通过 |
| 范围控制 | 不新增第二套驱动、融合器、物料接触求解器、资产包或测试框架。沿用一张根图、一套 SimHardware、一个物理时钟和一个限流写入器。传动与接触独立于显示网格 |
| 设计合理性 | 减滑架质量进 ElevatorModel，复核车型总账和轮载。改 L4 高度进 SuperstructureConstants，改进入时机进 CoralGraph。换厂商进 VisionConfig，MixedVisionTest 换侧。新车复用 hinge、slide 时只换装配和设备端口，C 不认队号 |
| 行为正确性 | 轮载随高度变化，左右摆臂换边，电梯双机和复位受净空保护，赛题按原始传感器闭环，跨厂商确有融合。支撑与显示均独立核算 |
| 边界与回归 | 同场混用两种轴数、启动错配、短时断样、未知联盟、断连、手动无事件、堵转、取消、禁用、旧版回放及默认车均有对照。保留严重丢时失败样本和追撞误差记录 |
| 一致性 | 对照根入口、架构、机构规则、日志、场景、桌面布局和源文件。未改厂商依赖、CTRE 生成项、Choreo、默认视觉配置或真车按键 |
| 交付可信度 | 仅本机 macOS arm64，桌面 Java 25、JNI、SIM、REPLAY 及 AdvantageScope。未测 Linux、Windows、实车、手柄、真实 CAN 断线、结构尺寸和动态标定。接触只覆盖已列部件，外参无实机校准，结论限于当前模型与输入 |

下一步最有价值的是称量滑架与末端、测量电池位置和每转行程，并核实臂线束极限。按这些结果重做高低位对照前，不能把训练模型给出的离地条件当作实车限制。

## 本次改动清单

相对 main `f994f93`，共 131 个文件，新增 58 个，修改 73 个，没有删除或重命名。文本 +10032 / −373 行，含移植、测试、文档与本报告。截图不按行计。

| 目录用途 | 新增文件 | 修改文件 | 增行 | 删行 |
| --- | ---: | ---: | ---: | ---: |
| 机器人程序和模块说明 | 18 | 20 | 3708 | 131 |
| 车型、设备与物理库 | 12 | 20 | 1606 | 147 |
| AdvantageScope | 1 | 1 | 365 | 4 |
| 普通测试与测试夹具 | 9 | 15 | 2616 | 26 |
| 整车场景与 Gradle 入口 | 2 | 10 | 715 | 28 |
| 根文档与参考手册 | 0 | 7 | 77 | 37 |
| 本任务的设计与实测 | 6 | 0 | 945 | 0 |
| 报告使用的桌面截图 | 10 | 0 | 0 | 0 |

<details>
<summary>展开逐文件目录树、用途与行数</summary>

`+` 表示新增，`改` 表示修改。目录行相对仓库根目录。

```text
./
├── 改 AGENTS.md  +4 −4  根规则与任务入口
├── 改 ARCHITECTURE.md  +19 −17  调度、供电与物理边界
└── 改 README.md  +1 −0  桌面体验入口
dashboards/advantagescope/
├── 改 README.md  +14 −4  模型导入、视图与手柄
└── + subzero.json  +351 −0  两个 3D 页与两张曲线图
docs/reference/
├── 改 coordinates-config.md  +8 −4  关节零位、挂点和坐标
├── 改 logging.md  +20 −8  设备、关节、回放与兼容性
├── 改 superstructure-template.md  +2 −0  按车型装配根图
└── 改 verification-scenarios.md  +23 −4  车型和场景命令
gradle/
└── 改 simtest.gradle  +5 −4  传递车型与运行超时
simulation/
└── 改 README.md  +11 −2  选择车型与驱动机构
simulation/robots/combat-a/java/frc/sim/combata/
├── 改 Actuators.java  +137 −0  双机驱动和轴端口接线
├── 改 Cameras.java  +6 −1  记录厂商、标称外参与实际安装位
├── 改 ChassisLog.java  +3 −3  按部位记录与区分外廓
├── + MaterialSimulation.java  +104 −0  自动事件和手动传感器输入
├── + MechanismLog.java  +67 −0  机构真值和组件位姿
├── 改 PhysicsLoop.java  +33 −11  统一积分与计时
├── 改 RobotHardwareSim.java  +22 −19  按车型接入唯一服务
├── 改 VehiclePower.java  +19 −10  两种车型的耗电支路
├── 改 WorldLog.java  +10 −3  整车日志与运行条件
└── 改 WorldOptions.java  +26 −4  配对检查、摆位与撞击配置
simulation/robots/subzero-2025/
└── + README.md  +40 −0  质量预算、传动与探针
simulation/robots/subzero-2025/java/frc/sim/subzero/
├── + ArmModel.java  +61 −0  臂与末端的质量和几何
├── + ChassisModel.java  +61 −0  梁、护垫、外廓和固定质量
├── + ElevatorModel.java  +81 −0  两级滑轨与虚功换算
├── + IntakeModel.java  +55 −0  翻转总成及辊接触面
└── + SubzeroModel.java  +19 −0  装配整车
simulation/src/main/c/
├── 改 contact.c  +3 −0  同一子步复用接触预求的加速度
├── 改 mujoco_jni.c  +1 −0  释放动态绑定
├── 改 vehicle.c  +114 −26  逐车解析关节和驱动器
└── 改 world.h  +7 −1  保存动态轴地址
simulation/src/main/java/org/frcsim/physics/
├── + BodySpec.java  +145 −0  局部惯量与碰撞形状
├── 改 ChassisSpec.java  +156 −3  外廓、质量与结构校验
├── + JointSpec.java  +58 −0  类型、范围、驱动和从动关系
├── 改 Mjcf.java  +75 −4  生成树状刚体及约束
├── 改 Mujoco.java  +60 −8  JNI 输入输出缓冲区
├── 改 MujocoWorld.java  +19 −2  按世界分配轴与控制量
├── 改 SwerveChassis.java  +106 −6  绑定转向、行走与附加关节
└── 改 Vector3.java  +23 −0  向量加法、缩放和点积
simulation/src/test/java/org/frcsim/physics/
└── + ArticulatedBodyTest.java  +204 −0  混跑、错绑、接触和倾覆
simulation/wpilib2027/org/frcsim/wpilib/phoenix/
├── + PhoenixJointMotor.java  +48 −0  双向换算设备转矩与机械量
├── + PhoenixRoller.java  +31 −0  轻量辊负载及堵转反馈
└── 改 PhoenixSwerve.java  +5 −44  复用同一电机换算
specs/20261223-1778-multibody-sim/
├── + plan.md  +216 −0  实现路径和设计取舍
├── + report.md  +428 −0  实测、失败、复测和边界
├── + research.md  +67 −0  原始依据和参数缺口
├── + spec.md  +64 −0  目标、范围与批准历史
├── + tasks.md  +40 −0  实施清单与里程碑
└── + test-plan.md  +130 −0  验收判据和命令
specs/20261223-1778-multibody-sim/assets/
├── + feedback.png  PNG  高位反馈与持料
├── + handoff.png  PNG  交接位
├── + high.png  PNG  高位真值
├── + impact.png  PNG  双车接触
├── + intake.png  PNG  伸出取料
├── + loads.png  PNG  轮载变化
├── + low.png  PNG  回零低位
├── + motion.png  PNG  目标、位置与到位
├── + steer.png  PNG  横移时舵角和姿态
└── + swing.png  PNG  侧伸摆臂
src/main/java/frc/robot/
├── 改 Robot.java  +20 −13  先恢复场地与车型再装配
├── 改 RobotContainer.java  +133 −20  接线、周期与资源关闭
└── + RobotVariant.java  +66 −0  车型身份记录与恢复
src/main/java/frc/robot/controls/
├── 改 ControlBindings.java  +61 −30  隔离练习和赛题按键
├── 改 ControlsAssembly.java  +6 −4  按车型组装输入
├── 改 DriverControls.java  +43 −0  赛题控制意图
├── 改 DriverIO.java  +10 −0  可回放的原始按钮
└── 改 DriverIOGamepad.java  +28 −6  两种手柄布局
src/main/java/frc/robot/field/
├── 改 FieldAssembly.java  +6 −0  核实原生场地
└── + ReefGeometry.java  +91 −0  接近侧和距离门
src/main/java/frc/robot/robotstate/
├── 改 AGENTS.md  +5 −5  发布组件与健康信息
├── 改 HealthState.java  +4 −4  新机构健康状态
└── 改 RobotComponentState.java  +93 −28  九组件与持料挂点
src/main/java/frc/robot/subsystems/
└── 改 AGENTS.md  +4 −2  按车型创建桌面设备
src/main/java/frc/robot/subsystems/arm/
├── + Arm.java  +297 −0  摆臂到位与持料判定
├── + ArmAssembly.java  +35 −0  模式与电机装配
├── + ArmConfig.java  +58 −0  设备参数、行程和容差
├── + ArmIO.java  +47 −0  传感器与输出契约
├── + ArmIOPhoenix.java  +241 −0  真实枢轴、辊和角度校准
└── + ArmIOSim.java  +20 −0  借出模拟设备端口
src/main/java/frc/robot/subsystems/drive/
└── 改 AGENTS.md  +1 −1  重置定位只改变估计
src/main/java/frc/robot/subsystems/elevator/
├── 改 Elevator.java  +54 −0  联动目标与回零许可
└── 改 ElevatorConfig.java  +7 −1  赛题到位窗口
src/main/java/frc/robot/subsystems/intake/
├── + Intake.java  +238 −0  翻转到位和挡光
├── + IntakeAssembly.java  +35 −0  模式与电机装配
├── + IntakeConfig.java  +62 −0  传动、位置和超时
├── + IntakeIO.java  +52 −0  输入及光束契约
├── + IntakeIOPhoenix.java  +198 −0  翻转、辊和 DIO
└── + IntakeIOSim.java  +24 −0  借出模拟设备端口
src/main/java/frc/robot/subsystems/vision/
├── 改 AGENTS.md  +1 −1  按车型选择三机或四机
└── 改 VisionConfig.java  +22 −0  1778 四机安装表
src/main/java/frc/robot/superstructure/
├── 改 AGENTS.md  +5 −0  默认与三机构根图的边界
├── + AlgaeGraph.java  +246 −0  Algae 动作和转移
├── + CoralGraph.java  +451 −0  交接、得分、锁侧与退出
├── + GameContext.java  +302 −0  选择、动作和持料归属
├── + MechanismKinematics.java  +267 −0  选角与联动净空
├── 改 Superstructure.java  +446 −14  唯一根图、自动句柄和退出
└── 改 SuperstructureConstants.java  +29 −2  数值目标与时序
src/simtest/java/frc/robot/
└── 改 SimScenario.java  +33 −1  注册新车场景
src/simtest/java/frc/robot/drive/
├── 改 ArenaChecks.java  +10 −6  核对车型、轮径和抓地
├── 改 ArenaScenario.java  +10 −0  平移、旋转和视野交接
├── 改 DriveChecks.java  +118 −3  轮载和批耗时
├── 改 DriveScenario.java  +21 −2  加减速与耐久输入
└── 改 SideImpactChecks.java  +24 −0  侧撞冲量和两车推进
src/simtest/java/frc/robot/power/
└── 改 BatteryChecks.java  +42 −11  两种支路数和整车耗电
src/simtest/java/frc/robot/superstructure/
├── + SuperstructureChecks.java  +174 −0  交接、到位、停止和显示
└── + SuperstructureScenario.java  +134 −0  红蓝切换与取料动作
src/simtest/java/frc/robot/support/
└── 改 SimSession.java  +13 −1  禁用切站与受控输入
src/simtest/java/frc/robot/vision/
└── 改 VisionChecks.java  +131 −0  整车四机融合统计
src/test/java/frc/robot/
├── 改 RobotContainerTest.java  +11 −1  保留默认装配及绑定回归
└── 改 SimHardwareTest.java  +32 −13  模拟端口与服务
src/test/java/frc/robot/controls/
└── 改 DriverIOGamepadTest.java  +25 −0  两种手柄互斥
src/test/java/frc/robot/field/
└── + ReefGeometryTest.java  +110 −0  换边和距离门
src/test/java/frc/robot/robotstate/
├── 改 GamePieceStateTest.java  +28 −0  持料变换与消失
└── 改 RobotComponentStateTest.java  +19 −1  编号、角度和父子变换
src/test/java/frc/robot/subsystems/arm/
└── + ArmQueriesTest.java  +124 −0  校准与持料时序
src/test/java/frc/robot/subsystems/elevator/
└── 改 ElevatorResetTest.java  +116 −1  嵌套滑轨和主从电机
src/test/java/frc/robot/subsystems/intake/
└── + IntakeQueriesTest.java  +56 −0  挡光与收放
src/test/java/frc/robot/subsystems/power/
├── 改 PowerDistributionSimTest.java  +42 −0  支路和满载
└── 改 PowerManagerTest.java  +39 −0  保护优先级
src/test/java/frc/robot/subsystems/vision/
├── 改 MixedVisionTest.java  +153 −0  四机换侧、基线和失效
└── 改 VisionRig.java  +3 −3  固定各位置随机种子
src/test/java/frc/robot/superstructure/
├── + MechanismKinematicsTest.java  +479 −0  角度分支、查表和净空
└── 改 SuperstructureTest.java  +432 −0  按键、自动、故障和退出
src/test/java/frc/robot/support/
├── + FakeArmIO.java  +56 −0  注入手臂读数
└── + FakeIntakeIO.java  +62 −0  注入翻转和挡光读数
src/test/java/frc/sim/combata/
├── 改 ImpactCarTest.java  +24 −0  对手车与摆位
├── + MaterialSimulationTest.java  +91 −0  传感器事件与取消时序
└── 改 WorldOptionsTest.java  +22 −1  场景、车型与世界匹配
src/test/java/frc/sim/subzero/
└── + SubzeroModelTest.java  +472 −0  静力、动态、尺寸和敏感性
src/test/java/org/frcsim/wpilib/phoenix/
├── 改 MotorDirectionTest.java  +5 −5  电机方向与反馈
└── 改 PhoenixSwerveTest.java  +11 −1  倾斜姿态与器件方向
```

</details>
