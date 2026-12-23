# 设计与维护边界

[需求](spec.md) · [架构与线程](../../ARCHITECTURE.md) · [独立库接入](../../simulation/README.md) · [验证方法](test-plan.md)

## 从驾驶输入到传感器

```text
手柄 / 模拟驾驶站 → 原机器人程序 → Phoenix 电机控制与限流
Phoenix 实际输出 → 轮轴转矩与负载 → MuJoCo 车身与轮轴、车载电池
物理结果 → 编码器、陀螺仪、相机和供电读数 → 原机器人程序
车身真值、接触、程序估计 → AdvantageKit → NT4 / WPILOG → AdvantageScope
```

模拟器通过设备读数影响控制。真值另写观察日志，供人和整车测试对照。关闭 AdvantageScope 不影响运行。启动自动时即使程序重设了定位，世界中的车、轮轴和已经曝光的相机帧也留在原处。

## 换车或换年改哪里

| 改动 | 所属位置 | 不应受影响的部分 |
| --- | --- | --- |
| 接触、轮胎、硬限位、电池 | [独立库](https://github.com/yuhao1118/frc-2027/tree/f994f93484612411c4ef3bc5ace1802474fb1492/simulation/src/main/java/org/frcsim/)和 [MuJoCo 接口](https://github.com/yuhao1118/frc-2027/tree/f994f93484612411c4ef3bc5ace1802474fb1492/simulation/src/main/c/) | 无 6766 设备编号或年度自动路线 |
| 设备库升级 | [年度适配](https://github.com/yuhao1118/frc-2027/tree/f994f93484612411c4ef3bc5ace1802474fb1492/simulation/wpilib2027/org/frcsim/wpilib/) | 通用物理与场地 |
| 新车、传动、接线、相机安装 | [车型装配](https://github.com/yuhao1118/frc-2027/blob/757d7b72f7af21c55bfebe6cdc02e4ffc914ad18/simulation/robots/combat-a/java/frc/sim/combata/) | 复用设备回写和接触求解 |
| 换赛季、复搭训练场 | [场地](../../simulation/fields/)与[摆场图](../../simulation/fields/practice/README.md) | 路线仍由机器人选择 |
| 训练路线与速度档 | [Choreo 工程](../../src/main/deploy/README.md)、[自动程序](../../src/main/java/frc/robot/opmode/auto/) | 场地无自动行为和判分 |
| 新增整车试验 | [驾驶输入与断言](../../src/simtest/java/frc/robot/drive/) | 不向控制暴露物理真值 |

[RobotContainer](../../src/main/java/frc/robot/RobotContainer.java) 仅在 SIM 通过服务装配模拟设备。[RobotHardwareSim](https://github.com/yuhao1118/frc-2027/blob/757d7b72f7af21c55bfebe6cdc02e4ffc914ad18/simulation/robots/combat-a/java/frc/sim/combata/RobotHardwareSim.java) 持有世界和设备适配。正式构建与 REPLAY 不加载 MuJoCo。手动、自动和无人验收共用物理入口。

## 每一步计算什么

1. [PhysicsLoop](https://github.com/yuhao1118/frc-2027/blob/757d7b72f7af21c55bfebe6cdc02e4ffc914ad18/simulation/robots/combat-a/java/frc/sim/combata/PhysicsLoop.java) 的设备回调目标为 5 ms，按经过的时间推进 1 ms 子步。单批超过 20 ms 的时间单独记录。停用后世界继续演化。
2. MuJoCo 解法向接触，轮地和轮坡的切向力只由[刷毛模型](https://github.com/yuhao1118/frc-2027/blob/f994f93484612411c4ef3bc5ace1802474fb1492/simulation/src/main/java/org/frcsim/physics/BrushTire.java)提供。纵横向滑动共用抓地上限，离地时没有牵引力。轮子角度独立积分。墙、底梁和保险杠仍有实体接触。
3. 回写电机轴、转向编码器、陀螺仪和供电。相机按曝光时的姿态采样，延迟后交给生产读取链。10 ms 主循环按[日志契约](../../docs/reference/logging.md)记录输入和观察值。
4. 只有 [ImpactCar](https://github.com/yuhao1118/frc-2027/blob/757d7b72f7af21c55bfebe6cdc02e4ffc914ad18/simulation/robots/combat-a/java/frc/sim/combata/impact/ImpactCar.java) 的两项试验加载第二台车。侧撞从 (6.2, 1.6) m 出发，在 1.5–2.6 s 请求向北 3 m/s。追撞从 (7.5, 7.15) m 出发，前 1.6 s 请求向东 3 m/s。其后制动，停用撤销驱动。时间表不能读取本车状态，碰撞只靠接触传力。

## 电池计算和初值

记 z 为按参考容量折算的剩余比例，p 为还没恢复的压降（V）。电流 I 单位 A，电阻单位 Ω。Rs 合并电池瞬时内阻、接头与主线，Rp 是持续取电带来的额外压降系数，τ 表示恢复速度。h 内电流为 I，区间结束新负载为 J。

```text
a        = exp(−h / τ)
z_next   = clamp(z − I h / (3600 Qref), 0, 1)
p_next   = a p + (1 − a) Rp I
V_bus    = Voc(z_next) − Rs J − p_next
```

[电池模型](https://github.com/yuhao1118/frc-2027/blob/f994f93484612411c4ef3bc5ace1802474fb1492/simulation/src/main/java/org/frcsim/power/Battery.java)按上一次电流累计电量，新负载立即改变压降。电量耗尽、供电不可用或设备裁剪电压时保留诊断，不能用来判断参数优劣。

| 条件 | 初始 z | Rs | 共用设置 |
| --- | --- | --- | --- |
| nominal | 100% | 15 mΩ | Qref=18 Ah，p=0 V，Rp=5 mΩ，τ=1 s |
| weak | 100% | 20 mΩ | 只增加串联阻抗，便于隔离接线或电池内阻的影响 |
| partial | 50% | 15 mΩ | 只改变起始电量 |

静置电压 Voc 在 z 为 0、25%、50%、75%、100% 时分别取 11.8、12.0、12.3、12.6、12.8 V，分段直线插值。曲线借自另一款 AGM 的厂商资料。表内电阻和时间常数是人为设定。电量只做收支记录，高倍率的可用容量、温度、老化和多时间尺度恢复待有数据再扩展。默认 WPILib 对照仅接受 nominal。

[静置曲线与校准依据](research.md#电池到底能信到什么程度) · [碰撞、曝光及电压记录](../../docs/reference/logging.md)
