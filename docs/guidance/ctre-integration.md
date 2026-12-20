# CTRE 底盘接入

CombatA（6766）使用 MK4i L3，CombatB（12429）保留原底盘。两车分别维护 CTRE 官方输入。SIM 与 A 实车共用轮组几何。

## 1. 参数入口

硬件参数和控制参数各有一个有效入口，模块顺序固定为 FL、FR、BL、BR。

| 维护对象 | 入口 | 实际消费者 |
| --- | --- | --- |
| CombatA（6766）硬件 | [swerve.json](../../generation/ctre/swerve.json) → `TunerConstants6766` | `DriveIOCombatA` 和 `DriveIOSim` 各自使用独立的轮组副本 |
| CombatB（12429）硬件 | [swerve-b.json](../../generation/ctre/swerve-b.json) → `TunerConstants12429` | `DriveIOCombatB` 直接使用 B 的轮组常量 |
| 质量、惯量、摩擦、驾驶限制与标定状态 | DriveConfig 的 A/B 工厂 | PathPlanner、SIM 模型和装配层读取普通 Java 数据 |
| 轮径、传动、耦合与模块位置 | 官方 SwerveModuleConstants | DriveConfig 读取轮组几何，A 还从 `SpeedAt12Volts` 读取速度上限 |
| 相机与灯带 | VisionConfig、LightsConfig | 各模块 Assembly 按模式与标定状态创建 IO |
| 路线模型与路点 | 官方 Choreo 项目 | 官方求解器生成 `.traj`，ChoreoLib 负责装载 |

例如 A 的轮径改在标准工具输入中，重新生成后同时影响真实轮组与 Java 模型。质量不属于 Phoenix 轮组硬件配置，在 DriveConfig 与 Choreo 模型分别填写。
不要增加中间模型 JSON、同步哈希或第二份模拟常量。

## 2. 接入步骤

先测量，再生成，最后通过真实设备确认方向与闭环。生成成功只说明工具产物可编译，不代表标定完成。

| 阶段 | 完整操作 | 结果与确认方式 |
| --- | --- | --- |
| 1 · 测量硬件 | 用 CTRE Tuner 核对设备 ID、总线、编码器零位、反向与电机型号；量轮径、轮组中心位置、质量和惯量 | 将数据填入对应 A/B 标准输入与 Java 模型。保留实际测量记录，未测项不填写为已标定 |
| 2 · 官方生成 | 在工程根运行下方生成命令；脚本调用官方 corvus，保留原始输出并调整包名和 Commands 资源边界 | 检查对应真实 IO 使用新常量，四轮顺序一致。官方生成结构不手改；标定参数（增益/极速）允许人工二次标定，再生成会覆盖标定值，重生成后必须 review 核对/恢复。包装不计算动力学或添加资产检查 |
| 3 · 制作路线 | 在官方 Choreo 打开 `src/main/deploy/choreo/6766-A.chor`，核对模型并制作、求解、保存两条简单测试路径 | `straight / arc` 从 `(2,2,0)` 起步；完整赛季路径开题后自行设计。禁止用项目脚本计算样本或轮力 |
| 4 · 编译与验证 | 执行下方标准构建和仿真命令，DS 选择路线；再按实车标定指南安排设备验收 | 普通测试与桌面仿真分别记录结果，真实 CAN、方向、电压与精度需实车证据 |

完整命令在工程根执行，需要 Java 25：

```sh
python3 scripts/generate_swerve.py
./gradlew spotlessApply
./gradlew build
./gradlew run -Dfrc.sim.pose=2,2,0
```

脚本同时重生成 A、B。即使只改一台车，也要核对另一台的生成物并保留其已确认的标定值。生成参数的实测范围见[实车标定](calibration.md)。
标定增益是 `TunerConstants` 的 `driveGains`/`steerGains`，由 native `SwerveModule` 构造时读取四轮常量中的增益并应用；不能在 DriveIOPhoenix 追加另一套参数覆盖生成值。

## 3. 模式与资源

CombatA 使用 CAN_S1 经典 CAN，里程计为 100 Hz。行走和转向都用非 FOC 电压控制，PathPlanner 使用对应的 X60 行走电机模型。实车和 SIM 都从 `TunerConstants6766` 深拷贝四组参数，在副本上把默认的 `FusedCANcoder` 改成 `RemoteCANcoder`，将行走和转向的峰值电压设为 ±12 V。

CombatB 沿用 FOC 电压控制和原有反馈。REPLAY 用 CombatA 配置重算，空 IO 不创建电机或 Pigeon。

### 仿真轮组的耦合比

[DriveIOSim](../../src/main/java/frc/robot/subsystems/drive/DriveIOSim.java) 只将 SIM 副本的 `CouplingGearRatio` 设为 0，再交给原生底盘与官方 `SimSwerveDrivetrain`。实车保留生成的耦合比。当前模型分别推进转向和驱动电机，转舵不会机械带动驱动转子。按实车比例补偿会让零轮速转舵产生多余运动。

Phoenix 的 `with` 方法直接修改对象，原生模块装配也会写入初始设备配置。复制轮组时一并复制增益、电机及编码器配置，禁止改写共享的生成值。`DriveConfig` 继续反映实车参数。SIM 原始转数缺少机械耦合，不能用于标定轮径或耦合比。

升级 Phoenix 后对照 `SwerveModuleConstants` 复核新增字段，再查官方模型的转子回填逻辑。若已模拟机械耦合，重新评估这处差异。用 [DriveIOSimTest](../../src/test/java/frc/robot/subsystems/drive/DriveIOSimTest.java) 检查纯转舵、前进和配置隔离，随后按[标准场景](../reference/verification-scenarios.md)跑弧线与取消重启。

### 资源边界

Drive 是唯一底盘 Mechanism，官方生成的 TunerSwerveDrivetrain 只作为设备后端。
Phoenix DAQ 回调只复制缓存测量入队；位姿估计由主线程的 `Drive` 处理。PathPlanner 负责最终轮组约束与轮力，不叠加第二套前馈。

轮径标定按各模块到机器人中心的实际距离计算，结果只写日志，不自动修改参数。
部署、真实电压和固件操作需要用户明确授权。

## 4. 后续维护

增加赛季路线时，在 Choreo 制作和求解 `.traj`，添加对应 `@Autonomous` 类，并在 `AutoFactory` 的 ROUTES 登记。
一个文件默认整条跟随；`pass / settle` 事件决定运动门，缺少末端 settle 时由跟随器补上。

质量、惯量、轮径、传动或几何变化后，在 Choreo 更新模型并重新求解。当前 `6766-A.chor` 和测试路线仍采用旧底盘模型。用于 MK4i 实车自动驾驶前，先同步模型、重新求解并验证轨迹。
原始传感器日志可用于重算定位和控制参数，无法替代参数变化后的真实运动验证。

相关指南：[实车标定](calibration.md) · [调参](tuning.md) · [坐标与参数](../reference/coordinates-config.md) · [CTRE 电机使用手册](ctre-motor-best-practices.md)。
