# 仿真模型的依据和限制

[设计](plan.md) · [实测对照](report.md) · [旧方案与完整调研](https://github.com/yuhao1118/frc-2027/blob/a2b740cc91483224e3d6000547e0e36c3e2e101f/specs/20261221-frc-simulation/research.md)

## 模型和设备

| 仓库 / 固定版本 / 入口 | 具体观察 | 选择 |
| --- | --- | --- |
| MapleSim [1b1e8ea · SimulatedArena](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/1b1e8ea7278de01d40a5ea14dffbaaf13381512a/project/src/main/java/org/ironmaple/simulation/SimulatedArena.java#L576-L585)、[SwerveDriveSimulation](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/1b1e8ea7278de01d40a5ea14dffbaaf13381512a/project/src/main/java/org/ironmaple/simulation/drivesims/SwerveDriveSimulation.java#L250-L258)、[SimulatedBattery](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/blob/1b1e8ea7278de01d40a5ea14dffbaaf13381512a/project/src/main/java/org/ironmaple/simulation/motorsims/SimulatedBattery.java#L73-L94) | 控制器和场地可独立推进 | 借用设备接入和可视化思路。车身接触交给三维求解器 |

## 195 的车怎么跑起来

直接核对 Team 195 自有 GitLab 上 [2026_sim 的 README](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/README.md#L1-15)，固定提交 `10d0ab9123d401e2be228ec09961c5f7ed5aa04d`。这是独立 C++ 模拟器，Godot 显示。设计时只读源码。实施阶段单独编译了上游轮胎函数作数值对照，未运行他们的完整模拟器。以下是这份实现能支持的结论。

| 源码 | 看到了什么 | 对 6766 的取舍 |
| --- | --- | --- |
| [模型装配](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/config/model_builder.cc#L566-610)和[执行器](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/sim/robot_runtime.cc#L17-55) | 每个轮组有转向轴和滚动轴。按关节地址读位置、角速度，给八个执行器写扭矩 | 采用关节划分。让编码器测轴转了多少，不能用车在地上走了多少反推 |
| [设备和供电](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/drive_controller.cc#L145-245) | 自己算电机输出、底盘供电、定子电流和扭矩 | 保留本项目 Phoenix 控制器与所有机构共用的电池。不能直接移植 195 的控制环 |
| [运行入口](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/apps/sim_server.cc#L234-240)、[轮胎接触](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/config/model_builder.cc#L226-251)、[施力](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/tire_controller.cc#L129-246) | 实际选择自写胎力，MuJoCo 提供法向支撑。按滑移建立切向力，并关闭原生轮胎切向摩擦 | 借鉴[防止重复施力的试验](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/tests/tire_mode_test.cc#L23-70)。直接采用同类刷毛模型，用现有设备驱动 |
| [理想传感量](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/config/model_builder.cc#L730-754)、[瞄准](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/apps/sim_server.cc#L1039-1052)、[模型的验证范围](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/docs/MODEL.md#L779-866) | 模型有理想关节、姿态与惯性量。瞄准使用真实位置。十场遥测比对没有验证全部抓地、惯量或传感器链 | 只采用机械建模与实测对照方法。Java、Phoenix、视觉回灌与定位独立性必须由我们自己验 |
| [MK5n 配置](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/config/mk5n_kraken.toml#L96-114)、[推进循环](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/apps/sim_server.cc#L1127-1144)、[依赖](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/cmake/Dependencies.cmake#L20-65) | 他们用了自己测出的磨损轮径，按子步施力，锁定 3.11.0 并有本地求解器修改 | 不复制轮径、摩擦系数、运行性能或补丁。采用同版本上游原版作为首个候选 |

## 轮胎和接触

| 能复用到哪一层 | 处理 |
| --- | --- |
| 数学方法 | 以轮胎接触点的纵向、横向滑动速度为输入。两个方向用不同刚度，合力共享抓地上限。低速平滑并计算回正力矩。参考[步长限制](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/tire_controller.cc#L152-226)，验证牵引力不会把滑动方向来回推反 |
| 源码与验证 | 用户确认已获 Team 195 复用许可。本项目用 Java 实现，按相同输入与上游 C++ [轮胎函数](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/tire_controller.cc#L152-226)做[数值对照](tasks.md#先验证最难的一步) |
| 标定值 | 195 自己将 [MK5n 轮胎参数](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/config/mk5n_kraken.toml#L232-250)标为估计。纵横刚度 8000 / 6000 N/(m/s)、回正力臂 12 mm 仅作初次对照，低速过渡 0.01 m/s 是数值参数。抓地系数按[本车配置](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java#L80-L94) 1.20 起步。不得把他们的 1.4 或磨损轮径当成本车实测 |
| 使用边界 | [195 自述的未解决问题](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/docs/MODEL.md#L469-486)包括断电沿坡滑动时未复现实车的轮组随行回正。因此这一工况记录偏差，不用它给实车调转向参数 |

**飞坡决定了我们要改接触时序。** 195 的[控制器接口注释](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/tire_controller.h#L14-32)明确使用前一步的法向载荷。平地轮载变化小，坡顶可能刚好从承重变成零。在同一状态先用 [mj_forward](https://mujoco.readthedocs.io/en/3.11.0/APIreference/APIfunctions.html#mj-forward) 预求轮载，再施加胎力并积分一次。这个选择增加了求解开销，预求轮载也可能和最后实际轮载不同。

## 引擎能替掉的代码与不能替掉的代码

[MuJoCo 3.11.0](https://github.com/google-deepmind/mujoco/releases/tag/3.11.0) 固定 `b85fdca54f0e0038b804af146a0b4e94199e00d0`。已核对 [mujoco.h](https://github.com/google-deepmind/mujoco/blob/b85fdca54f0e0038b804af146a0b4e94199e00d0/include/mujoco/mujoco.h)、[mjdata.h](https://github.com/google-deepmind/mujoco/blob/b85fdca54f0e0038b804af146a0b4e94199e00d0/include/mujoco/mjdata.h) 和 [mjtype.h](https://github.com/google-deepmind/mujoco/blob/b85fdca54f0e0038b804af146a0b4e94199e00d0/include/mujoco/mjtype.h)。

- [建模文档](https://mujoco.readthedocs.io/en/3.11.0/modeling.html)和 [MJCF 参考](https://mujoco.readthedocs.io/en/3.11.0/XMLreference.html)支持用一个自由车体、转动关节、固定几何和接触描述本题。车架跨坡由几何和力产生。MuJoCo 不知道 6766 的轮胎、重心、镜头标定和电池内阻，需要外部输入和对照。
- **一个会把磨损实验做错的细节。** 同优先级几何体的摩擦参数按分量取较大值。若轮胎从 1.20 调到 0.96，地面仍为 1.20，实际接触可能仍是 1.20。用显式接触对让轮地、轮坡都只有法向约束。检查 `contact.dim` 和实际外施的胎力，不能只看配置里的系数。原生对照组才查 `contact.friction`。梁板摩擦单列。软接触有缓慢滑移，要测静置、横向拖动和启停。
- [仿真时序](https://mujoco.readthedocs.io/en/3.11.0/programming/simulation.html)与 [C API](https://mujoco.readthedocs.io/en/3.11.0/APIreference/APIfunctions.html)区分积分前的动力学结果和积分后的状态。`mj_step` 后不能默认所有派生量已刷新。用 `mj_contactForce` 取接触坐标系下的力，区分接触发生的时间、物体顺序和作用方向。若数值失稳触发内部重置，时间和状态连续性检查必须将其标为失败。

## 练习场和赛场

**先定外框。** 按 [FIRST 2026 图纸第 2 页左下角](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-dimension-dwgs.pdf#page=2)，中国区域赛使用 AndyMark 围栏。取 [WPILib 2026.2.2 对应布局的 field](https://github.com/wpilibsuite/allwpilib/blob/v2026.2.2/apriltag/src/main/native/resources/edu/wpi/first/apriltag/2026-rebuilt-andymark.json#L580-L583)，与本工程 fields-java 2027.0.0-alpha-8 的 `org/wpilib/fields/frc/2026-rebuilt-andymark.json` 中 field-dimensions 一致，长 16.518 m、宽 8.043 m。面积 132.854 m²，较 256 m² 减少 48.1%。只借内场长宽，矩形边界、障碍和训练标签自己设计，历年 2026 预设仍用 Welded。不预言下一年尺寸，也不把驾驶台、设备与人员通道算入内场。

FIRST [2021 At Home Challenges Manual，§2.4.4](https://firstfrc.blob.core.windows.net/frc2021/Manual/2021AtHomeChallengesManual.pdf#page=21) 用约 9.144 × 4.572 m 空地和 0.762 m 网格布置标志物。[§2.4.7–8，图 2-5 至 2-8，ANC1–9](https://firstfrc.blob.core.windows.net/frc2021/Manual/2021AtHomeChallengesManual.pdf#page=25) 分开规定 AutoNav 自动赛和 Hyperdrive 驾驶赛。自动有 Barrel Racing、Slalom、Bounce。最后一条还有必须碰的星标。手动多一条跑两圈的 Lightspeed Circuit。那一届没有名为“双 8”的官方自动项目。

练习场借用了少量标志物、连续变向和重复摆场的思路。双 8、折返与穿门路线为本项目设计，几何见[摆场单](../../simulation/fields/practice/README.md)。车底净距受梁、护板、模组安装高度和轮胎磨损共同影响，MK5n 型号不能单独决定通过能力。[直面坡和底梁推导](https://github.com/yuhao1118/frc-2027/blob/a2b740cc91483224e3d6000547e0e36c3e2e101f/specs/20261221-frc-simulation/research.md#飞坡依据)保留图纸页码与假设。

### 历年地面结构如何复核

各场加载当前 fields-java 2027.0.0-alpha-8 的原生 Field。官方图纸的英寸按 0.0254 m 换算，中心对称处从实际场长宽折回。蓝方 (0,0) 均在左下。以下近似描述固定场地，可用于判断走哪条线，实车擦边仍须按现场尺寸检查。

**2024 CRESCENDO。** [平面图与标签第 239–240 页](https://firstfrc.blob.core.windows.net/frc2024/FieldAssets/2024FieldDrawings.pdf#page=239)正反视角不同，以第 240 页的标签坐标为准。两侧沿 x 镜像。Source 用 76.1 in 和 30° 切去两处底角。[舞台第 76、88 页](https://firstfrc.blob.core.windows.net/frc2024/FieldAssets/2024FieldDrawings.pdf#page=76)给柱间 85.90 in 和 12 in 方桁架。以 14–16 号标签中心确定舞台中轴，按等边布置反推三根柱的中心。柱面净距约 2.18 m，省略底板、上部件及链条，不能据此判断限高。音箱下部取 [FIRST 手册 §5.6.1](https://firstfrc.blob.core.windows.net/frc2024/Manual/HTML/2024GameManual.htm) 的 36⅛ in 深及图纸第 177、179 页的 41、77.96 in 框宽近似成梯形，中心与 7 号标签处于同一个 y 坐标。侧边 AMP 贴墙处理。

**2025 REEFSCAPE，Welded。** [总图第 3–5 页](https://firstfrc.blob.core.windows.net/frc2025/FieldAssets/2025FieldDrawings.pdf#page=3)与[第 162 页 Reef](https://firstfrc.blob.core.windows.net/frc2025/FieldAssets/2025FieldDrawings.pdf#page=162)。蓝方近面距端墙 144 in，正六边形对边 65.49 in，故 x=3.6576 到 5.3210 m。四角设置斜墙，取长向 48+249.49−231.66 in、宽向按端墙 217.25 in 分余量。Barge 支脚对照 [FIRST 手册 §5.4](https://firstfrc.blob.core.windows.net/frc2025/Manual/HTML/2025GameManual.htm)和第 123–125、130–131 页。两侧在场外，只有中间支撑拦车。72 in 底板很薄，取 60 × 12 in 包络近似中央桁架及斜撑低处，省略悬挂笼、枝杈和活动件。

**2026 REBUILT，Welded。** [总图第 3–4 页](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-dimension-dwgs.pdf#page=3)、[Hub 第 25 页](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-dimension-dwgs.pdf#page=25)。蓝方 Hub 中心线距底边墙 182.11 in。取 47 in 正方形的下部，蓝面 x=4.0287 m 左右。上方接球斗超出底座的部分不算墙。Bump 每段沿宽 73 in，沿长 47 in，仅用标线显示。Trench 在通道内侧留 12 in 支撑，支撑外侧到护栏约 50.35–50.67 in。居中的 0.9 m 车理论上左右各约 19 cm。此处只验证平面通行，不表示实车能过 22.25 in 净高。中央道具不占地面。 [第 28 页 Tower 立柱图](https://firstfrc.blob.core.windows.net/frc2026/FieldAssets/2026-field-dimension-dwgs.pdf#page=28)给出两柱内距 32.25 in 和厚度 1.5 in。按后墙向内 40 至 43.5 in 建模，塔架横向中心按场宽中线偏 11.38 in，地板边缘、支架和横梁不增加侧墙。支撑沿行进方向近似为 12 in。

## 供电

### 电池到底能信到什么程度

- [WPILib 2027 alpha-8 · 4817543 · BatterySim.java](https://github.com/wpilibsuite/allwpilib/blob/4817543253e343afcf2b630537e995d74d21db62/wpilibj/src/main/java/org/wpilib/simulation/BatterySim.java#L13-L44) 与本地 JAR 反汇编一致。默认 `max(0, 12 − 0.020 × ΣI)`，可以给其他开路电压与电阻，没有电量、时间或卸载后的慢恢复。150 A 对应 9 V，归零立即 12 V。官方提供写回入口。
- [PowerConfig](../../src/main/java/frc/robot/subsystems/power/PowerConfig.java) 和 [PowerManager](../../src/main/java/frc/robot/subsystems/power/PowerManager.java) 对新版输入低于 10.2 V 立即进 CRITICAL，低于 11 V 连续 0.5 s 或电机超过 264 A 连续 1 s 进 CONSERVE，缺电流另行保护。电压高于 11.6 V 且电机数据完整、低于 240 A 连续 2 s 才恢复一级。用默认静态式，50 A 就到 11 V、90 A 到 10.2 V、低于 20 A 才高于 11.6 V。这解释了为何要单独核对电池假设。不得反过来修改阈值让样例通过。
- [MK ES17-12 产品类型](https://andymark.com/products/mk-es17-12-12v-sla-battery-set-of-2) 与 [MK 厂商放电表第 1 页](https://www.revrobotics.com/content/docs/ES17-12_User_Guide.pdf#page=1)。这款 AGM 在 0.9 A 放至 10.5 V 才给出 18 Ah，18 A 与 54 A 放至同样的 9.6 V 分别给出 9.6 和 6.3 Ah。不能拿额定容量除以比赛电流算剩余分钟。交流内阻不等于带主线的实际压降电阻。
- [一阶铅酸实测与拟合，图 7–10](https://repository.library.noaa.gov/view/noaa/9727/noaa_9727_DS1.pdf#page=7) 用串联电阻和一组电阻电容解释加载瞬降与随后的缓变。[EPA / SAE 2017-01-1211](https://www.epa.gov/sites/default/files/2017-06/documents/sae-2017-01-1211-modeling-validation-of-12v-lead-acid-battery-for-stop-start-technology.pdf#page=2) 以两组电阻电容建模汽车 AGM。本版只借结构，先选可用短日志辨认的一组，汽车电池的容量与动态系数不直接移入本车。
- [East Penn 第 2 页的 AGM 静置电压表](https://www.eastpennmanufacturing.com/wp-content/uploads/EPM-Heavy-Duty-AGM-Guide-Technical-Update-1401.pdf#page=2) 用于起始曲线。刚充放过电时读数会偏，不从某一帧带载电压反推电量。[FRC 1736 实车报告第 17 页](https://www.chiefdelphi.com/uploads/default/original/3X/4/4/4471663f1238c99aa13be9e3389842693f6da3b2.pdf#page=17) 的串联等效阻抗约 25 mΩ。它说明要连同接线看压降，不能直接当 6766 的电池内阻再叠加接线和慢压降。

### 有了本车数据以后

先固定电池编号、初始状态来源、参考容量、温度条件和电压测点。优先用有效且同钟的配电总电流、电压日志，逐电机电流用来解释负载分配。缺总电流时注明常驻负载估算与采样滞后。用电流跳变前后的电压差估合并 Rs，用持续负载和恢复尾部估 Rp、τ。只有一个总线测点无法拆出主线与电池，只有短脉冲也难区分 Rp 和 τ。缺激励时保留范围，不强行拟合。

按电池和场次留出独立复核数据，固定同一条电流序列，比默认 WPILib、同数据拟合的静态电阻和一阶模型的电压误差、最低点、低压时长、保护档位与恢复时刻。静态已足够或动态没有稳定改善就保留更简单的结论。电压模型离线复算用于检查拟合，控制策略另跑闭环。不得用同一场拟合后再宣称预测准确。
