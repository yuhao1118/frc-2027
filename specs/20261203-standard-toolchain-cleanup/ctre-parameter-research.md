# CTRE 底盘参数维护调研

CTRE 生成器输出的 Java 本身使用 Phoenix Builder API。
当前项目的问题是生成参数没有进入真实设备构造，另有一套 Java 参数重新配置同样的模块。

**建议保留官方生成的模块常量，让真实 IO 直接消费；删除从另一套 DriveConfig 重建相同模块参数的逻辑。**

## 1. 官方提供的做法

CTRE 的 Tuner X 向导负责模块配置与实物方向检查，可以生成整个工程，也可以只生成 TunerConstants。官方还明确建议保存工具的工程设置，方便重新生成。[1]

生成代码先用标准 factory 填写共同的传动比、轮径和增益，四个轮组再分别提供设备 ID、偏置、位置和反转参数。

最终把 DrivetrainConstants 和四个模块常量交给 SwerveDrivetrain。[2]

因此“使用生成器”和“调用 Builder”不是互斥的两个控制方案。官方生成代码已经在调用 Builder；需要避免的是两份重复参数互相覆盖。

| 维护方式 | 官方依据 | 适用含义 |
| --- | --- | --- |
| Tuner X 生成常量 | 生成页提供 Generate only TunerConstants，并建议保存设置 | 适合已有项目，保留自有 IO/命令，只替换标准硬件参数 |
| 直接调用 Builder / Factory | Phoenix 官方 API 文档给出完整模块和底盘构造 | 可以手工维护 Java 参数，不要求必须调用生成器 |
| 在 TunerConstants 中继续调参 | CTRE Next Steps 和 AdvantageKit 调参说明直接修改该类的参数 | 官方没有把生成文件定义成永远不能修改的文件 |

AdvantageKit 模板同样提供两种设置入口：

- **生成器入口**：用 Tuner X 选择“只生成 TunerConstants”；为适配自己的 IO，移除默认 CommandSwerveDrivetrain import 和工厂方法。
- **手工入口**：直接在 TunerConstants 填写传动比、轮径、CAN、轮组位置、偏置等。

它还要求把辨识得到的前馈、轮径和 PID 更新到该参数类。模拟控制增益另放 ModuleIOSim，机器人质量、惯量、摩擦和自动控制增益则在控制层维护。这些不同职责的参数并不要求混到一份生成文件中。[3]

模板与本项目的控制结构不同，不能照抄它的增益：模板文档明确说明，它在 Talon 固件中应用传动比，因此 PID/前馈单位与 CTRE 默认整车封装存在差异。

## 2. 三支队伍的实际代码

本轮检查 254、1678、6328 的 2025 公开源码，并沿设备构造追踪参数消费者。以下是三个可核验样本，不据此推断整个 FRC 的使用比例。

| 队伍 | 参数放在哪里 | 真实设备如何使用 | 多机器人处理 |
| --- | --- | --- | --- |
| 254 | CompTunerConstants、PracTunerConstants，另有 SimTunerConstants | 选定来源提供 DrivetrainConstants 和模块常量，传给 Phoenix SwerveDrivetrain 的 IO | 比赛车、练习车、仿真各自选择常量来源 |
| 1678 | GeneratedConstants，带 Tuner X 生成头 | createDrivetrain 直接把四个生成模块常量传给 GeneratedDrivetrain | 同一参数类按 isComp 选择偏置和部分设备 ID |
| 6328 | 手工 DriveConstants、ModuleConfig 和模块 IO 常量 | ModuleIOComp/Dev 直接配置 TalonFX、CANcoder 或模拟电压编码器，不使用 Phoenix 整车 SwerveDrivetrain | moduleConfigsComp/Dev 与不同模块 IO 分开 |

### 2.1 254：独立常量

CompTunerConstants 与 PracTunerConstants 都保留 Tuner X 生成头。Constants 根据机器人类型选择来源。

RobotContainer 把相应底盘和轮组配置交给 DriveIOHardware，其构造器直接将收到的 modules 传给 Phoenix 的父类。[4]

可参考的是“不同车有不同常量来源，IO 不再用另一套数值重新拼模块”。不照搬其先创建一个底盘对象、再从对象获取参数的装配方式：本项目应直接传配置，设备只在真实 IO 创建一次。

### 2.2 1678：条件选择

GeneratedConstants 的四个模块常量由同一个标准 factory 创建；createDrivetrain 直接消费这些常量。Drive 的构造则调用这个工厂，没有再从另一套 DriveConfig 重建模块。[5]

其偏置和部分电机 ID 用 RobotConstants.isComp 选择，证明生成类经过了队伍扩展。它采用三目及自带 Subsystem 的写法，本项目不照搬这些风格与资源结构。

### 2.3 6328：自有轮组

DriveConstants 为两台机器人分别定义 ModuleConfig 列表，模块 IO 读取其中的 ID、偏置和方向。IO 自己配置电机反馈比、控制请求与状态信号，定位和轮组解算也由自己的控制层承担。[6]

这是手工维护 Java 参数的实际例子，但不能把它描述成“6328 使用 Phoenix 整车 Builder，所以我们也应删除生成器”。它根本没有采用与本项目相同的 Phoenix 整车封装。

## 3. 对当前项目的建议

本项目已经采用 Phoenix SwerveDrivetrain、全 CTRE 轮组和 Pigeon。与之更接近的是 CTRE 官方生成流程及 254/1678 的参数消费方式。

建议把方案调整为生成常量优先：

1. 保留官方 CTRE 输入和生成产物；corvus 可以作为官方 CLI 包装继续使用，不添加项目 shape 检查。
2. A/B 真实 IO 使用各自的标准 DrivetrainConstants 和四轮模块常量，删除另一份 ID、偏置、增益和硬件模型重建。
3. DriveConfig 保留模式、commissioned、标定版本，以及质量、惯量、驾驶限制等控制数据。
4. 共有的轮径、传动比和轮组位置由所选标准模块常量投影为普通 DriveModel 数据，供控制和独立物理模型使用，不再复制五个数字或生成 SwerveSimulationConstants。
5. 继续保留 Drive 的唯一资源身份和 Localization 的唯一控制位姿；不引入厂商示例中的第二个 Subsystem。

例如更新前左轮编码器偏置时，修改有效的标准来源，最终进入 Phoenix 的就是该模块常量。不会再出现“生成文件已经变化，但 IO 用另一套 Java 偏置覆盖它”的情况。

如果最终决定完全手工维护 Java 参数，官方 Builder 仍然合法；此时应彻底删除闲置生成链。两种方式都必须只有一个有效的模块参数来源。

## 4. 当前规则需要区分的地方

官方及队伍实践支持生成后直接标定，但当前仓库要求生成文件禁止手改。这是项目维护选择，不是 CTRE 的强制规则。

在用户确认调整该规则前，实施仍遵守现有约定：工具管理的参数修改标准输入后重新生成。若采用“生成一次后直接在参数类标定”的官方常见方式，必须先确认后续以 Java 为维护入口，避免重新生成覆盖已标定的值。

本次只提出生成常量优先的建议，没有把用户的调研请求当成实施授权，也没有替用户决定生成文件的维护规则。

对仿真边界，本机同版本 Phoenix 源码确认：

- SwerveModuleConstants 公开 WheelRadius、DriveMotorGearRatio、SteerMotorGearRatio、LocationX、LocationY 等数据，可以读取标准参数构造纯模型。
- `26.70.0-alpha-2` 的 CANBus(String) 构造只保存名称，不在该构造中访问 JNI。
- 设备由 SwerveDrivetrain 构造器创建；读取参数不等于调用这个构造器。

这支持在架构上直接消费标准参数，但不代替完整类初始化链、桌面 JNI 和 REPLAY 的运行验证。实施时仍要确认配置读取没有创建设备，也不把原生类初始化问题通过第二套手抄模型掩盖。

## 5. 来源与复查

官方文档于 2026-12-03 读取，通用示例仍含 2026 WPILib 包名。队伍源码固定在以下 2025 公开版本；本轮仅比较维护模式，不宣称它们的代码已兼容本项目 2027 alpha。

| 来源 | 版本定位与关键位置 |
| --- | --- |
| CTRE 当前项目 API | 本机 wpiapi-java `26.70.0-alpha-2` sources.jar；CANBus.java:180–182；SwerveModuleConstants.java:291–351 |
| 254 | `ae1aa582b1cadb8462e6cb90718880d11a8f42b1`；Constants:102–107、RobotContainer:58–73、DriveIOHardware:53–57 |
| 1678 | `413a90e6e4c61083dc9497a07ede19749744192e`；GeneratedConstants:127–225、Drive:34 |
| 6328 | `3ea1eb036b2dc06e4ecb14d98bba7f602a1cd62a`；DriveConstants、ModuleIOComp、RobotContainer:114–177 |

第一轮复查从常量定义追到真实设备构造，避免把“存在生成文件”误当作“实际使用生成参数”。第二轮按相同维度检查三支队伍，明确 6328 的整车控制结构不同，并检查官方手工调参说明与本项目规则的差别。

未运行队伍工程、没有操作真车，也没有修改机器人源码。外部源码临时检出放 `/tmp`；引用用 Git 版本定位，不新增项目哈希检查。

<a id="ref-1"></a>**[1]** [CTRE：生成项目、只生成 TunerConstants 与保存设置](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/tuner-swerve/generating-running-project.html)。

<a id="ref-2"></a>**[2]** [CTRE：Swerve Builder API 及生成代码完整示例](https://v6.docs.ctr-electronics.com/en/latest/docs/api-reference/mechanisms/swerve/swerve-builder-api.html)；[CTRE：在生成参数中设置电流限制](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/tuner-swerve/next-steps.html)。

<a id="ref-3"></a>**[3]** [AdvantageKit：TalonFX(S) 模板的生成、手工配置与标定](https://docs.advantagekit.org/getting-started/template-projects/talonfx-swerve-template/)。

<a id="ref-4"></a>**[4]** 254：[比赛车参数](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/CompTunerConstants.java#L110-L250)、[来源选择](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/Constants.java#L102-L107)、[IO 装配](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/RobotContainer.java#L58-L73)、[原生构造](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/subsystems/drive/DriveIOHardware.java#L53-L57)。

<a id="ref-5"></a>**[5]** 1678：[参数差异与模块构造](https://github.com/frc1678/C2025-Public/blob/413a90e6e4c61083dc9497a07ede19749744192e/src/main/java/frc/robot/subsystems/drive/GeneratedConstants.java#L127-L225)、[Drive 实际消费](https://github.com/frc1678/C2025-Public/blob/413a90e6e4c61083dc9497a07ede19749744192e/src/main/java/frc/robot/subsystems/drive/Drive.java#L29-L35)。

<a id="ref-6"></a>**[6]** 6328：[手工参数](https://github.com/Mechanical-Advantage/RobotCode2025Public/blob/3ea1eb036b2dc06e4ecb14d98bba7f602a1cd62a/src/main/java/org/littletonrobotics/frc2025/subsystems/drive/DriveConstants.java)、[模块硬件实现](https://github.com/Mechanical-Advantage/RobotCode2025Public/blob/3ea1eb036b2dc06e4ecb14d98bba7f602a1cd62a/src/main/java/org/littletonrobotics/frc2025/subsystems/drive/ModuleIOComp.java)、[机器人装配](https://github.com/Mechanical-Advantage/RobotCode2025Public/blob/3ea1eb036b2dc06e4ecb14d98bba7f602a1cd62a/src/main/java/org/littletonrobotics/frc2025/RobotContainer.java#L114-L177)。
