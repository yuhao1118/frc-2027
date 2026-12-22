# 四轮底盘仿真库

面向四轮独立转向底盘。核心只依赖 Java 25 和 dyn4j 5.0.2，使用米、秒、千克、弧度。没有队号、赛题、设备、控制器或日志依赖。所有状态由创建它的调用者持有，物理操作在同一线程执行。

## 轮胎模型的来源

[BrushTire](src/main/java/org/frcsim/physics/BrushTire.java) 按 Team 195 已确认可复用的 [tire_model.cc](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/tire_model.cc) 用 Java 重新实现。接触冲量限制参考同一版 [tire_controller.cc](https://gitlab.team195.com/cyberknights/ros2/robots/2026_robot/2026_sim/-/blob/10d0ab9123d401e2be228ec09961c5f7ed5aa04d/src/swerve/tire_controller.cc)。纵横刚度 8000、6000 N/(m/s)、低速过渡 0.01 m/s 和力臂 0.012 m 是对照输入。轮胎与地毯组合还需实测。感谢 CyberKnights 团队公开模型并允许复用。

## 先跑一个小例子

在仓库根执行 `./gradlew :simulation:passage :simulation:test`。[Passage](src/example/java/example/Passage.java) 让两种宽度的车以 10° 夹角滑过两种门。仅 0.90 m 车过 1.00 m 门时应碰到墙。

接到另一个 Gradle 工程时可单独复制本目录，在对方 settings.gradle 中加 `include 'simulation'`。在桌面源集的 dependencies 中加 `desktopImplementation project(':simulation')`，若只写独立桌面应用则使用 `implementation`。无需复制机器人源码。项目自己的发布包不应把桌面库放在机器人运行时类路径上。

## 一次物理步

1. 用 [Arena](src/main/java/org/frcsim/Arena.java) 设置固定步长（建议 0.0025 s）。添加静态矩形、圆或逆时针凸多边形。地面函数按世界坐标返回每个接地点的摩擦倍率。
2. 用 [ChassisSpec](src/main/java/org/frcsim/ChassisSpec.java) 设置质心处矩形外廓、质量、转动惯量、轮径、每只轮轴端的等效惯量、轴承阻力矩、接触参数和各轮位置与静态载荷占比。车身 +X 向前、+Y 向左，逆时针为正。调用 `car` 摆车，初速采用场地坐标。开局不得重叠，第一步后不能搬车。
3. 每台车调用 [drive](src/main/java/org/frcsim/SwerveChassis.java)，顺序与建车相同，给出实际舵角与有符号轮轴转矩 N·m。保持至下次更新。一个世界的所有车共用一次 `Arena.step()`。返回该子步内每对接触物体的开始、持续或分离，以及法向冲量 N·s。
4. `state()` 给出当前位置、场地与车身速度、连续轮角、轮速和滑速。按传动比换成转子转数回填设备。传感器用这份物理状态，控制器用自己的估计。碰撞后两者可以不同。

[Tire](src/main/java/org/frcsim/Tire.java) 先按轴端转矩积分，再迭代消除接地点相对滑动。每轮纵横冲量合量受摩擦系数 × 轮载 × 步长约束，打滑时轮轴继续转。dyn4j 处理水平保险杠碰撞。在平地稳定行驶时使用静载，进入坡面后由接触点分担车重。

## 在同一场地增加直坡

在摆车前把 [Ramp](src/main/java/org/frcsim/Ramp.java) 登记到场地。下面的坡脊位于场地坐标 (12, 7.15)，车沿 +X 或 −X 通过。调整位姿的航向可旋转坡。长度包含两面，宽度沿局部 Y。最后三项分别为入口竖边高、顶高、坡角。

```java
var arena = new Arena(.0025);
arena.ramp("Bump", new Ramp(new Pose(12, 7.15, 0),
    1.12776, 1.60, .015494, .1654302, Math.toRadians(15)));
```

- 换车从 `ChassisSpec.Underbody` 开始。以新轮平地时的机身原点为基准给出质心高、轮轴高、横滚与俯仰惯量、滑动摩擦和车底长方体清单。`Part` 用部件名、中心 X/Y、长宽、下沿净空和厚度描述一块梁或板。只改实际轮径就能使整车随磨损降低。旧构造器默认无底部硬件，无法检验托底。
- 用 `state().pose()` 判水平碰撞，用 `state().spatial().origin()`、`roll()`、`pitch()` 与原有航向定位车模和相机。机头上仰时俯仰为负，左轮抬高时横滚为正。`spatial().center()` 是质心，`angularVelocity()` 是场地系角速度。
- 判断离地先查各轮 `normalImpulse()` 和 `gap()`，再查 `spatial().parts()`。四轮卸载时还有可能是车梁架在坡顶。`contacts()` 含本步实际承重点及法向，面编号可按位组合，地面 1、坡口 2、斜面 4、顶面 8、侧壁 16。坡不触发保险杠碰撞事件。
- [接触计算](src/main/java/org/frcsim/GroundContact.java)在每次迭代里先统一分配支撑，再统一计算摩擦。每步最早接触处可以细分，仍只向设备交付一次。`spatial().firstFault()` 非空表示出现过倾角超过 30°、穿入超过 3 mm 或求解超出预算等问题，不能再用这一趟判断性能。数值溢出会抛出异常，停止向设备回填。
- [过坡试验](src/test/java/org/frcsim/RampMotionTest.java)和[底部硬件对照](src/test/java/org/frcsim/UnderbodyTest.java)可单独运行。轮缘斜切按球面近似，硬件按刚性外包。没有模拟胎面压缩、悬挂、底板变形、钩挂和翻车，空中也不能越过水平碰撞框。实车过坡前要复核车底尺寸与地形。

## 加一台陪练车

同一 `Arena` 再调用一次 `car`，给车体不同的名字并留开两副保险杠。要让它自己动，可以配 [DefenderDrive](src/main/java/org/frcsim/DefenderDrive.java)，传入这台车对应的底盘参数和自己的电池规格。每个子步在 `Arena.step()` **之前** 调用一次 `drive(dt, active, vx, vy)`。vx、vy 为场地系 m/s。禁用时 active 传 false，交给接触和阻力减速。两台车都准备好之后只推进世界一次。

- 建议先试固定来车，再接[本工程的延迟观察和防守动作](../src/desktop/java/frc/robot/sim/Defender.java)。[防守范围](../src/desktop/java/frc/robot/sim/DefenseZone.java)属于地图，库里没有赛季坐标。
- 四轮同向，速度请求最多 3 m/s，加速度请求最多 3 m/s²。驱动功率按 80% 效率估计，各轮另加与转矩平方成比例的铜耗和整车待机负载。对手电池随子步结算。本车电池按设备采样结算，两者不共用 HAL。不能用陪练车的电流去标定本车。

## Phoenix 6 适配

[年度设备桥](wpilib2027/org/frcsim/wpilib/PhoenixSwerve.java) 由采用方的单独桌面源集编译。见 [Gradle 配置](../gradle/simtest.gradle) 和 [本队装配](../src/desktop/java/frc/robot/sim/ArenaModel.java)。本版支持 TalonFX、CANcoder 和 Pigeon2，使用零耦合的私有轮组副本。传入机械安装方向、磁偏角和对应电机模型，不要再调用原厂整车 update。

在设备线程按实际经过秒数调用 [StepClock](src/main/java/org/frcsim/StepClock.java)。有待推进子步时，先调一次 `readOutputs`，随后每个子步对所有车调 `apply`，整个场地统一 `step`，最后调用一次 `writeSensors`。主线程只消费已完成的批次。实际接入另一组设备时先对照左右轮驱动符号、原地转舵和陀螺方向，升级 Phoenix 后须重测。

## 一块车载电池

[Battery](src/main/java/org/frcsim/Battery.java) 每车单独创建，在同一时钟按顺序推进。先把各电机供电电流的正值和常驻负载相加。上一组电流维持到下一次测量，所以初次传入的时长为 0。物理子步不重复扣电。

```java
var cell = new Battery(Battery.Spec.agm(.015), 1.0);
var on = cell.advance(0, 100);      // 突加 100 A
var off = cell.advance(1.0, 0);     // 一秒后卸载
var rest = cell.advance(1.0, 0);    // 又静置一秒
```

`off.beforeVolts()` 是刚卸载前的端电压，`off.volts()` 是同一时刻刚卸载后的电压。电量 `charge()` 为参考容量比例，`ampHours()` 和 `wattHours()` 是本次累计支出。剩余电量用总电流积分，慢压降对每段恒定电流用指数解。能量以相邻时刻的平均负载电压估算。换车时可用 `Battery.Spec` 传容量、串联电阻、极化电阻、时间常数和静置电压函数。电量耗尽或电压不再为正时 `usable()` 为 false，保留原值供诊断。

默认 18 Ah、5 mΩ 极化电阻、1 s 时间常数及传入的串联电阻用于压力试验。[静置曲线来源和适用边界](../specs/20261221-frc-simulation/research.md#电池到底能信到什么程度)列出校准方法。缺少电池分场实测时不能预测剩余比赛分钟、温升或老化程度。

## 相机曝光

[ExposureCamera](wpilib2027/org/frcsim/wpilib/ExposureCamera.java) 属于年度适配层，依赖对应年度的 PhotonVision 和 WPILib。保留项目原有的 VisionSystemSim 和 PhotonCamera。用这个类替换需要观测的 PhotonCameraSim，按相机分别传入曝光时间判定和只读观察函数。单次遮挡时仍由原库投影空目标列表，其他相机正常。把实际安装位姿交给 `addCamera`，把图纸位姿留给原来的估计器。两者一起改会抵消待测误差。

[本车装配](../src/desktop/java/frc/robot/sim/VisionTrial.java) 和[整车试验](../docs/reference/verification-scenarios.md#相机装偏与短时失视)展示固定偏差与失视。换年度先核对官方 `consumeNextEntryTime` 和 `process` 的调用顺序、纳秒时间单位，再核对投影、相机上报与原始输入三处的时间。普通驾驶沿用原生相机。
