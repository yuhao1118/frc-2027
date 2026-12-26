# CTRE 底盘接入

本工程让真实底盘直接使用 CTRE 官方生成参数，控制与独立仿真读取同一份轮组几何。
CombatA 已迁移 2026 旧车参数；CombatB 与 A 同型，`swerve-b.json` 与 `swerve.json` 同结构（仅 team_number 不同），B 复用 A 同型基线（非 B 实测）。

## 1. 参数入口

硬件参数和控制参数各有一个有效入口，模块顺序固定为 FL、FR、BL、BR。

| 维护对象 | 入口 | 实际消费者 |
| --- | --- | --- |
| CombatA（6766）硬件 | `generation/ctre/swerve.json` → `TunerConstants6766` | DriveIOCombatA 将官方底盘及四轮常量传给 Phoenix |
| CombatB（12429）硬件 | `generation/ctre/swerve-b.json` → `TunerConstants12429` | DriveIOCombatB 使用独立 B 常量；与 A 同型基线，逐车 encoder offset 入口独立 |
| 质量、惯量、摩擦、驾驶限制与标定状态 | DriveConfig 的 A/B 工厂 | PathPlanner、SIM 模型和装配层读取普通 Java 数据 |
| 轮径、传动、耦合、模块位置与模块极速 | 官方 SwerveModuleConstants | DriveConfig 只读取并投影，不再重建硬件配置 |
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
| 3 · 制作路线 | 在官方 Choreo 打开 [6766 A 项目](../../src/main/deploy/choreo/practice-v3-6766-a.chor)，核对模型并求解、导出固定训练路线 | 按[部署说明](../../src/main/deploy/README.md)复核门、起点和停车。完整赛季路径开题后设计。禁止用项目脚本计算样本或轮力 |
| 4 · 编译与验证 | 执行下方标准构建和仿真命令，DS 选择路线；再按实车标定指南安排设备验收 | 普通测试与桌面仿真分别记录结果，真实 CAN、方向、电压与精度需实车证据 |

完整命令在工程根执行，需要 Java 25：

```sh
python3 scripts/generate_swerve.py
./gradlew spotlessApply
./gradlew build
./gradlew run -Dfrc.sim.pose=2,2,0
```

corvus 输入只提供其标准格式支持的字段；生成文件中的 PID、电流限制、反馈类型和极速示例不等于实测标定。
电压基线增益是 `TunerConstants` 的 `driveGains`/`steerGains`，由 native `SwerveModule` 构造时读取四轮常量中的增益并应用；不能在 DriveIOPhoenix 追加另一套参数覆盖生成值。

## 3. 模式与资源

实车 COMBAT_A/B 用各自的生成常量创建原生底盘。REPLAY 使用空 IO，由 AdvantageKit 恢复输入，不创建电机或 Pigeon。

[DriveConfig](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java) 的 `checkOutputs` 在装配前核对车型，按电流轴检查模式、电机型号、标定版本、批准记录、安培增益和峰值。桌面场景显式传入输出选项时，[SimMain](../../src/simtest/java/frc/robot/SimMain.java) 在启动框架前调用同一检查，让 Gradle 能收到参数错误。6766-A 实车只确认了行走轴为 Kraken X60。该车转向和 12429-B 两轴型号未核实，拒绝电流模式。TalonFX 只标识控制器。仿真两轴的 [Kraken X60 设置](../../simulation/robots/combat-a/java/combata/installation/MotorWiring.java) 只适用于 SIM。当前没有核准的电流候选，默认双电压。

[DriveAssembly](../../src/main/java/frc/robot/subsystems/drive/DriveAssembly.java) 每次装配复制模块参数，行走峰值匹配打滑电流，转向峰值不得超过定子上限。[DriveIOPhoenix](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) 启动时逐台读一次整机配置，仅首次返回 `RxTimeout` 时重试一次。输出类型与装配不符立即拒绝启动。双电压只核对各台 Slot0 与下发副本，不额外查询 Pro 许可。读回失败或增益未确认时可普通驾驶，禁止响应试验。

任一轴选择电流时，八台设备都要核验通过。电流轴还要逐台确认 Pro 许可有效，将正负峰值和 Slot0 读数独立对照核准参数。失败时查看启动错误里的设备 ID 和原因，不得沿用电流参数回退到电压。首次下发前即检查反馈时效，首次下发后 100 ms 再查实际模式，运行故障锁存停车。参见[分轴反馈](../reference/logging.md#分轴反馈)与[逐车试验卡](drive-validation.md)。

### 仿真轮组的耦合比

`DriveAssembly.modules` 为 [DriveIOSim](../../src/main/java/frc/robot/subsystems/drive/DriveIOSim.java) 从 `TunerConstants6766` 按 FL、FR、BL、BR 派生四份轮组副本，只将副本的 `CouplingGearRatio` 置零。仿真中行走和转向是独立关节，转舵不会机械带动驱动转子。按真实耦合比补偿会在静止转舵时引入轮程。

Phoenix 的 `with` 方法直接修改对象，原生模块装配也会写入初始设备配置。复制轮组时一并复制增益、电机及编码器配置，禁止改写共享的生成值。`DriveConfig` 继续反映实车参数。SIM 原始转数缺少机械耦合，不能用于标定轮径或耦合比。

[Phoenix 设备仿真](../../simulation/devices/ctre/PhoenixSwerve.java) 把各电机的转矩电流按安装方向和传动比折到轴端。供电电流只用于电源。[设备回调](../../simulation/robots/combat-a/java/combata/world/PhysicsLoop.java) 每 5 ms 接收输出，按 1 ms 物理步推进，一批只回填一次转子、编码器和 Pigeon。升级后检查左右同向与单轮反装。

升级时对照 `SwerveModuleConstants` 复核新增字段，再查转子与编码器反馈。若模型已模拟机械耦合，重新评估这处差异。用 [DriveIOSimTest](../../src/test/java/frc/robot/subsystems/drive/DriveIOSimTest.java) 和独立物理测试检查配置、纯转舵和方向。

### 资源边界

Drive 是唯一底盘 Mechanism，官方生成的 TunerSwerveDrivetrain 只作为设备后端。
Phoenix DAQ 回调[批量刷新原始信号缓存](ctre-motor-best-practices.md#35-daq-getter-refresh-约定)后复制测量入队。位姿估计由主线程的 `Drive` 处理。PathPlanner 负责最终轮组约束与轮力，不叠加第二套前馈。

轮径标定按各模块到机器人中心的实际距离计算，结果只写日志，不自动修改参数。
部署、真实电压和固件操作需要用户明确授权。

## 4. 后续维护

增加赛季路线时，在 Choreo 制作和求解 `.traj`，添加对应 `@Autonomous` 类，并在 `AutoFactory` 的 ROUTES 登记。
一个文件默认整条跟随；`pass / settle` 事件决定运动门，缺少末端 settle 时由跟随器补上。

质量、惯量、轮径、传动或几何变化后，在 Choreo 更新模型并重新求解；新轨迹重新验证，不沿用旧路径成绩。
原始传感器日志可用于重算定位和控制参数，无法替代参数变化后的真实运动验证。

相关指南：[实车标定](calibration.md) · [调参](tuning.md) · [坐标与参数](../reference/coordinates-config.md) · [CTRE 电机使用手册](ctre-motor-best-practices.md)。
