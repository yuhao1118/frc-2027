# CTRE swerve 底盘接入指南

这份文档带你把**一台新的 CTRE Phoenix 6 swerve 底盘**接进本工程。按下面的步骤顺序做,每一步都写清做什么、改哪里、怎么算完成。

先记住三件事,后面反复用到:

1. **模块顺序固定 FL / FR / BL / BR**(前左、前右、后左、后右),接错直接错位。
2. **实车真正读的是 `DriveConfig`,不是生成文件**。`TunerConstants.java` 只贡献一个类型,改它的静态常量不影响实车。
3. **生成文件不能手改**。改输入后用脚本重生成。

三层配置各管一摊,改一处要同步另外两处:

| 层 | 文件 | 谁写 |
| --- | --- | --- |
| corvus 输入 | `generation/ctre/swerve.json` | 人填 |
| 生成 Java | `src/main/java/frc/robot/generated/TunerConstants.java`、`SwerveSimulationConstants.java` | 脚本生成,禁手改 |
| 运行时配置 | `src/main/java/frc/robot/subsystems/drive/DriveConfig.java` | 人填 |
| 物理模型 | `generation/models/<配置id>.json` | `exportModels` 生成,禁手改 |

换底盘要动的文件地图:

```
generation/ctre/swerve.json          ✏️ 第 2 步改
generation/models/<id>.json          🔁 第 4 步重生成(项目自定中间文件,只给 py 脚本读)
deploy/choreo/<id>.chor              🔁 第 4 步重生成(Choreo 工程,底盘模型从配置填)
deploy/choreo/*.traj                 🔁 第 4 步重生成(标定轨迹,禁手改)
src/main/java/frc/robot/
  Constants.java                     ✏️ 只在接第三台车时改(附录 A)
  Robot.java                         ✏️ 只在接第三台车时改(附录 A)
  generated/TunerConstants.java      🔁 第 2 步重生成(禁手改)
  generated/SwerveSimulationConstants.java 🔁 第 2 步重生成(禁手改)
  subsystems/drive/DriveConfig.java  ✏️ 第 3、6 步改
  subsystems/drive/DriveIOPhoenix.java ✏️ 只在电流保护/转向 KS·KV 不同时改
```

---

## 第 1 步：量机器人,记下硬件清单

先把能量的都量出来、记成一张表,后面照着填。这一步不动任何代码。

### 1.1 量长宽

量两个尺寸,都按轮接地面中心算,记成**英寸**(corvus 用英寸,`DriveConfig` 再换米):

- **前后轴间距** → `vertical_track_size_in`(轴距 wheelbase)
- **左右轮间距** → `horizontal_track_size_in`(轮距 trackwidth)

示例底盘是 22.834 in × 22.834 in(≈0.58 m × 0.58 m),正方形。

### 1.2 定正方向

本工程坐标约定(见 [坐标、时间与配置](reference/coordinates-config.md)):

- 机器人 **X 朝前、Y 朝左**
- 旋转**逆时针为正**

把 Pigeon 装上车后,确认它的朝向:Pigeon 的 X 轴是不是指向车头?不是的话,量出安装角(度),后面填 `pigeonYawDegrees`。Pitch/Roll 同理(水平安装就是 0)。

### 1.3 定模组顺序和 CAN ID

按 **FL / FR / BL / BR** 给每个模组编号,每个模组三个设备各一个 CAN ID(0–62,全车唯一):

| 模组 | 驱动电机 ID | 转向电机 ID | 编码器 ID |
| --- | --- | --- | --- |
| FL | _ | _ | _ |
| FR | _ | _ | _ |
| BL | _ | _ | _ |
| BR | _ | _ | _ |

示例是 1/2/3、4/5/6、7/8/9、10/11/12,Pigeon 用 13,全车同一 CAN 总线 `can_s1`。把总线名和是否 CAN FD 也记下。

### 1.4 查传动参数

| 参数 | 去哪要 | 示例值 |
| --- | --- | --- |
| 轮径(半径) | 量轮子半径,记米 | 0.0508 m(2 in) |
| 驱动传动比 | 模组规格表(MK4i L2 = 6.75) | 6.75 |
| 转向传动比 | 模组规格表(= 12.8) | 12.8 |
| 耦合比 | 架空转向采样测,没有就 0 | 0 |
| 电机型号 | 看电机 | 驱动 `Falcon500`/`KrakenX60`;转向任意 TalonFX(含 `KrakenX44`) |

> 驱动电机型号填进 `motor` 字段(物理模型用,目前只认这两种);转向电机 Phoenix 自动识别,`KrakenX44` 也能用,不用配。

### 1.5 完成标志

一张表写清:轴距/轮距、Pigeon 安装角、四模组各三个 CAN ID、总线名与 CAN FD、轮径/传动比/耦合比、电机型号。这张表是后面所有步骤的输入。

---

## 第 2 步:写 corvus 输入,生成 CTRE 代码

把第 1 步的硬件清单填进 corvus 输入,然后跑脚本生成原生设备类。

### 2.1 改 `generation/ctre/swerve.json`

字段对照:

| 第 1 步记的 | corvus 字段 |
| --- | --- |
| 轴距(英寸) | `options.vertical_track_size_in` |
| 轮距(英寸) | `options.horizontal_track_size_in` |
| 轮径(英寸) | `options.wheel_radius_in` |
| 驱动/转向/耦合比 | `options.module_config.drive_ratio` / `steer_ratio` / `coupling_ratio` |
| 总线名 | `options.gyro.canbus`(及每个 device 的 `canbus`) |
| Pigeon ID | `options.gyro.id` |
| 各模组三 ID | `modules[].drive_motor.device.id` / `steer_motor.device.id` / `encoder.id` |
| 编码器零位 | `modules[].encoder_offset`(没标定先 0) |
| 转向/编码器反向 | `modules[].is_steer_inverted` / `is_encoder_inverted` |
| 驱动反向(按左右侧) | `options.is_left_inverted`(FL/BL)、`is_right_inverted`(FR/BR) |

> 注意:corvus 的驱动反向是**按左右侧**两条全局开关;`DriveConfig` 里改成了逐模块,两边要对齐。

### 2.2 跑生成脚本

```sh
python3 scripts/generate_swerve.py
```

它会下载官方 corvus 工具,生成两样东西:

- `src/main/java/frc/robot/generated/TunerConstants.java`(提供 `TunerSwerveDrivetrain` 类型)
- `src/main/java/frc/robot/generated/SwerveSimulationConstants.java`(纯 Java 几何,给 macOS 仿真/回放用)

### 2.3 完成标志

两个生成文件更新。**别手改生成文件**——改输入后重生成。

---

## 第 3 步:填运行时配置 `DriveConfig`

这一步填实车真正读的配置。打开 `src/main/java/frc/robot/subsystems/drive/DriveConfig.java`,改 `combatA()` 或 `combatB()`(看你接到哪台车)。

### 3.1 填 `DriveModel`(整车参数)

| 参数 | 单位 | 字段 | 示例值 | 来源 |
| --- | --- | --- | --- | --- |
| 驱动电机型号 | — | `motor` | `KrakenX60` | 第 1 步(物理模型,只认 Falcon500/KrakenX60) |
| 整车质量 | kg | `massKg` | 54 | 称重 |
| 转动惯量 | kg·m² | `inertiaKgMetersSquared` | 6.0 | 估算/辨识 |
| 轮径 | m | `wheelRadiusMeters` | 0.0508 | 第 1 步 |
| 驱动/转向/耦合比 | — | `driveRatio`/`steerRatio`/`couplingRatio` | 6.75/12.8/0 | 第 1 步 |
| 轴距/轮距 | m | `wheelbaseMeters`/`trackwidthMeters` | 0.58/0.58 | 第 1 步 |
| 驾驶限速 | m/s | `maxVelocity` | 4.0 | 手感设定(≤ 模组极速) |
| 模组带载极速 | m/s | `maxModuleVelocity` | 4.7 | 实测 12 V 带载 |
| 最大角速度 | rad/s | `maxOmega` | 6.0 | 手感设定 |
| 轮地摩擦 | — | `friction` | 1.2 | 估测 |
| 打滑电流 | A | `slipCurrentAmps` | 80 | 实测打滑时的定子电流 |
| 最大转向角速度 | rad/s | `maxSteerRate` | 12.0 | 转向约束 |
| CAN FD | — | `canFd` | true | 决定里程计 250/100 Hz |
| 总线名 | — | `canBus` | `can_s1` | 第 1 步 |
| Pigeon ID | — | `pigeonId` | 13 | 第 1 步 |
| Pigeon yaw/pitch/roll | 度 | `pigeonYawDegrees` 等 | 0/0/0 | 第 1 步安装角 |
| 驱动 KP/KS/KV | — | `driveKP`/`driveKS`/`driveKV` | 0.2/0/0.124 | 第 6 步 SysId 标定 |
| 转向 KP/KD | — | `steerKP`/`steerKD` | 100/0.5 | 调参 |
| Pro 授权 | — | `proLicensed` | false | true 用 FusedCANcoder |

> **三个坑**:① 转向电机不在配置里——Phoenix 把所有 TalonFX(KrakenX44/X60、Falcon500)同等对待、自动识别,转向特性靠 `steerKP`/`steerKD` + `maxSteerRate` 体现,`KrakenX44` 转向不用改任何东西。② 转向 `KS=0.1`、`KV=1.59` 是写死在 `DriveIOPhoenix.moduleFactory` 的,不从配置读,换底盘若转向响应不同要改 IO。③ 驱动/转向电流保护(驱动 supply 40 A、转向 stator 40 A / supply 20 A)也写死在 `moduleFactory`,断路器不同的底盘要改这里。
>
> `motor` 字段是**驱动电机**的物理模型,目前只认 `Falcon500`/`KrakenX60`。要用 `KrakenX44` 当**驱动**电机才需扩 `MotorModels`(WPILib 2027 已有 `getKrakenX44`)和 `DriveModel` 构造校验。

### 3.2 填四个 `ModuleCalibration`(逐模组,FL/FR/BL/BR)

按第 1 步的表填:`driveId` / `steerId` / `encoderId` / `offsetRotations`(先 0,第 6 步标定)/ `driveInverted` / `steerInverted` / `encoderInverted`(先 false,第 6 步定方向)。

### 3.3 标定状态先关着

`commissioned` 先填 `false`,`calibrationVersion` 填 `example-unmeasured-v1`。这样装配层不会创建任何电机,安全。

### 3.4 完成标志

`DriveConfig.combatA()`(或 B)整段填完,字段单位和第 1 步对得上,`./gradlew build` 能编译过。

---

## 第 4 步:导出物理模型,重生成轨迹,校验

`DriveConfig` 一改,下游一串东西(物理模型、Choreo 工程、标定轨迹)得跟着重算。先说清它们各是什么、为什么要跟着改。

### 4.1 这条链路怎么走(先看数据流)

`DriveConfig` 是唯一参数源头,下游全是它导出来的:

```
DriveConfig (Java,唯一源头)
   │  ./gradlew exportModels
   ▼
generation/models/<id>.json    ← 项目自定的中间导出,只给 py 脚本读
   │  python3 tools/generate_trajectories.py
   ▼
deploy/choreo/<id>.chor        ← Choreo GUI 工程(底盘模型已从配置填好)
deploy/choreo/*.traj           ← 标定轨迹
deploy/pathplanner/<id>-model.json
generated/ChoreoVars.java
```

四个产物各是什么、谁读:

- **`generation/models/<id>.json`**:**本项目自定的中间文件,不是 WPILib/CTRE 的要求**。它把 `DriveConfig` 的底盘模型(质量、惯量、轮径、传动比、几何、电机扭矩等)导出成 JSON,专门喂给 Python 轨迹脚本,免得脚本里再抄一遍 Java 常量。**运行时没人读它**——仿真 `PhysicsWorld` 直接读 `DriveConfig`,不碰这个 JSON;只有 `generate_trajectories.py` 读它。由 `./gradlew exportModels`(跑 `ModelExport`)生成。
- **`deploy/choreo/<id>.chor`**:Choreo GUI 的工程文件,`config` 段装底盘模型(mass/inertia/gearing/radius/vmax/tmax/模组位置)。**在本项目里它也是 py 脚本生成的**,模型从 `DriveConfig` 流过来,不用你在 GUI 里手填。
- **`deploy/choreo/*.traj`**:自动阶段机器人走的预设路径,每个采样点带场地位姿、速度和**四轮前馈轮力(牛)**。`FollowTrajectory` 按"轨迹速度前馈 + 位置 PID"跟踪它。DS 里的 `straight` / `arc` / `figure8` / `rotateTranslate` / `return` / `continuous` 六条标定路径就是这些(`Hold` 是原地不动)。
- **`ChoreoVars.java`**:同次生成的 Java 常量,给自动用。

> **关于 Choreo GUI**:你说的对——标准做法是在 Choreo GUI 里建工程、录底盘模型、画路线、用它的求解器生成 `.traj`。本项目现在反过来:以 `DriveConfig` 为唯一源头,py 脚本**连 `.chor` 带标定 `.traj` 一起生成**,底盘模型从配置流进 GUI 工程,不手填。这六条是按保守曲线直接生成的,**没过 Choreo 求解器优化**,只用来在新车上验证走直线/弧线/8 字准不准;正式赛季路线才回 Choreo GUI 画,那条工作流(赛季路线进 GUI、资产清单同步)是后续的事,见 [自动规则](../src/main/java/frc/robot/pathplanning/AGENTS.md)。

### 4.2 为什么换底盘必须重生成

轨迹里烤进去的**四轮前馈轮力**,是用机器人模型(质量、惯量、轮距、轮径、传动比)算出来的。换底盘后这些全变了,旧轨迹里的轮力还是给旧车算的,新车跑自动会前馈不对——所以换底盘后必须重跑 `generate_trajectories.py`。

### 4.3 命令(按顺序跑)

```sh
./gradlew exportModels                  # ① 生成 generation/models/<id>.json(文件名=配置 id)
python3 tools/generate_trajectories.py  # ② 按新模型重算 .chor / .traj / ChoreoVars.java
./gradlew build                         # ③ 编译 + 普通测试 + 格式
```

### 4.4 完成标志

`build` 通过;`generation/models/<id>.json` 和 `deploy/choreo/*.traj` 都已更新。

---

## 第 5 步:仿真里先跑通

上真车之前,先在桌面仿真里把链路跑通,几何错位会在这步暴露。

```sh
./gradlew run -Dfrc.sim.pose=0,0,0
```

打开 DS 配好手柄,使能 Teleop。看几样东西:

- 四轮位置对不对(用 AdvantageScope 看 `Drive/ModuleTargets`,转向别反)
- 平移/横移/旋转方向对不对(X 前、Y 左、逆时针正)
- `VisionSystemSim-main/Sim Field` 里机器人真值和估计位姿一致

### 完成标志

仿真里能正常开,方向、轮位、位姿都符合预期。仿真用 CombatA 配置,所以这步验证的是 `combatA()`。

---

## 第 6 步:实车标定

这一步在真车上把第 3 步里那些"先填 0 / false"的值实测出来,改回 `DriveConfig`。完整流程见 [实车标定](guidance/calibration.md),这里按顺序列:

| 标定项 | 得到的字段 | 怎么测 |
| --- | --- | --- |
| 架空方向 | `driveInverted`/`steerInverted`/`encoderInverted` | 手动低速,X 锁轮,确认正向/横移/旋转/停车 |
| 编码器零位 | `offsetRotations`(±0.5 转) | 所有轮朝前,断电重启后复核 |
| 驱动增益 | `driveKS`/`driveKV` | DS 选八个 SysId opmode,电压辨识 |
| 轮径 | `wheelRadiusMeters` | DS 选 `WheelRadius` opmode,累积 4π IMU 转角反算 |
| 耦合比 | `couplingRatio` | 转向 SysId,底盘静止,驱动转数对转向转数回归 |
| 质量/惯量/摩擦/极速 | `massKg`/`inertiaKgMetersSquared`/`friction`/`maxModuleVelocity` | 称重 + 实测;4.7 m/s 是带载极速假设 |
| 转向 KP/KD | `steerKP`/`steerKD` | 地毯调参,见 [调参规则](guidance/tuning.md) |

> 每改一次 `DriveConfig`,都要重跑第 4 步(导出模型 + 轨迹 + 校验)。

### 完成标志

`DriveConfig` 里所有字段都换成实测值,`calibrationVersion` 递增,第 4 步校验通过。

---

## 第 7 步:上线 commissioning + 烟测 + 验收

标定完,把硬件闸门打开,做实车验收。

1. **打开闸门**:`DriveConfig` 里 `commissioned = true`,`calibrationVersion` 递增。这之前装配层一直不创建电机。
2. **重跑第 4 步**:模型 + 轨迹 + 校验。
3. **原生烟测**(Windows/Linux):`./gradlew phoenixSmoke -Pprofile=<你的配置id>`,确认 Phoenix 原生库能连上设备。macOS 不加载 Phoenix native swerve。
4. **实车验收**:CAN 通信、固件版本、定位精度、CANdle 动画恢复。按 [底盘规则](../src/main/java/frc/robot/subsystems/drive/AGENTS.md) 的"改动后验证"做。

> **硬约束**:不擅自提交、推送、部署、刷固件或动真实电压,除非用户明确要求。烟测与实车验收涉及真车,需用户授权后再做。

### 完成标志

实车能开、定位准、CAN/固件/精度/CANdle 都验过。报告里区分普通测试和实车,没跑过的平台不能写成已通过。

---

## 附录 A:接的是第三台车(新队号)怎么办

上面默认把新底盘接到现有代号(6766-A 或 12429-B)。如果要**三台车并存切换**,要多动模式层:

1. `Constants.java`:加 `TEAM_COMBAT_C` 队号、`Mode.COMBAT_C`,`resolveMode()` 按队号落到新代号,`isRealCombat` 把它算进去。
2. `DriveConfig.java`:加 `combatC()`,仿 `combatA()` 返回新底盘配置。
3. `Robot.java`:选 profile 的分支加 `COMBAT_C → DriveConfig.combatC()`。
4. 新增 `DriveIOCombatC extends DriveIOPhoenix`,`super(DriveConfig.combatC())`;`DriveAssembly.realIO` 的 `switch` 加 `COMBAT_C` 分支。
5. `ModelExport.java`:目前只导 `combatA()`,新代号要进仿真/轨迹就扩展它导出 `models/<新id>.json`。
6. 视觉/灯效若也随车不同,各自 `*Config.combatC()` 同理加。

只是临时换底盘就用上面的七步,不用动这里。

---

## 附录 B:易错点速查

- **模块顺序固定 FL / FR / BL / BR**,数组 sample-major 展平。
- **改 `DriveConfig` 才影响实车**,改 `TunerConstants.java` 的静态常量没用。
- **生成文件禁手改**,改输入后重生成。
- **转向 KS/KV(0.1/1.59)和电流保护写死在 `DriveIOPhoenix.moduleFactory`**,换底盘不同要改 IO。
- **`commissioned=false` 不建硬件**,没标定先关着,安全。
- **`motor` 字段是驱动电机的物理模型**,目前只认 `Falcon500`/`KrakenX60`;转向电机任意 TalonFX(含 `KrakenX44`)都行,Phoenix 自动识别。要用 KrakenX44 当**驱动**电机才需扩 `MotorModels` + `DriveModel` 校验。
- **改几何/传动/质量要重跑** `exportModels` → `generate_trajectories.py`。
- **CAN FD 决定里程计频率**:true 250 Hz,false 100 Hz。

相关:[底盘规则](../src/main/java/frc/robot/subsystems/drive/AGENTS.md) · [架构与线程边界](../ARCHITECTURE.md) · [坐标、时间与配置](reference/coordinates-config.md) · [实车标定](guidance/calibration.md) · [调参规则](guidance/tuning.md) · [迁移记录](../specs/20261130-season-starter/migration.md)
