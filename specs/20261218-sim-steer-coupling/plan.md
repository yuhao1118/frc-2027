# 从哪一层修

## 只让仿真装配知道这个差异

问“为什么只转舵，车却跟着走”，先看 [DriveAssembly](../../src/main/java/frc/robot/subsystems/drive/DriveAssembly.java) 的 SIM 分支，再进 [DriveIOSim](../../src/main/java/frc/robot/subsystems/drive/DriveIOSim.java)。与同级 `DriveIOCombatA/B` 一样，这里决定给 [DriveIOPhoenix](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java) 哪四组轮组参数。保留现有文件和依赖方向。

1. 在 `DriveIOSim` 内用一个具名方法逐轮从 `TunerConstants6766` 的 FL、FR、BL、BR 创建新 `SwerveModuleConstants`。用公开的带类型字段和构建方法逐项传递 ID、零位、方向、几何、传动、控制、反馈、限流和仿真参数。仅将转舵与驱动的耦合比设为 0。增益和三份可变初始配置各用其官方 `clone()` 隔离。
2. 由构造器一次准备四轮数组，交给父类构造器和 `DriveSimModel`。保留原车的总线和 Pigeon 装配。5 ms 线程继续只推进官方模型、发布快照，关闭时先停线程再关原生 IO。
3. 依照[底盘接入](../../docs/guidance/ctre-integration.md)和[电机手册](../../docs/guidance/ctre-motor-best-practices.md)，保持 Velocity / Position、Voltage + FOC、轮力、限流、既有信号频率和 DAQ 路径。无二次 apply 或周期改参。轮径、驱动比、转向比、质量、几何和 Choreo 模型均未变，不重算路径。

直接对共享对象调用 setter 会污染后续装配。复制整套 Tuner 文件会形成第二份参数来源。选择逐轮派生，代价是 Phoenix 升级时要对照新增字段，并用纯转舵用例复核官方模型是否已支持耦合。届时若模型支持，移除这处差异即可。日后实车重新标定仍只改官方来源。

## 怎样看停车

[DriveIOSimTest](../../src/test/java/frc/robot/subsystems/drive/DriveIOSimTest.java) 直接验证轮组、底盘响应和配置隔离。[AutoChecks.finish](../../src/simtest/java/frc/robot/auto/AutoChecks.java) 检查整车本次日志。沿用 [AutoScenarios](../../src/simtest/java/frc/robot/auto/AutoScenarios.java) 已有的 0.35 s 观察期，无需新场景、模拟手柄改动或验收逻辑的单测。

- 到位沿用独立预期终点和已有稳定窗口。取消段只走 `cancel`。重启只对第二段检查完成。
- 停车从本段最后一个使能帧按时间戳往前取足 100 ms，全部位于完成之后，不能借禁用后的读数。整段 Idle 检查、原有观察时长下限和输入完整性检查都保留。速度超限或证据缺失时验收失败，指明时间和信号。
- 单列完成时、观察末的估计与模型位置和最短朝向误差，标出观察期内首次越界和最大误差。用同一预期终点和原阈值，分别注明来源。超出容差要在终端和报告中明确写出，不能把速度达标写成持续保位通过。

## 影响范围

- [轮径标定](../../src/main/java/frc/robot/commands/drive/WheelRadiusCalibration.java) 会按真实传动扣除耦合，弧线跟随不走这段。保留 `DriveConfig` 对真实参数的投影和原始传感器日志。当前简化 SIM 的转子不包含这项机械运动，不能用它校准实车轮径或验证耦合系数。
- 在[底盘接入](../../docs/guidance/ctre-integration.md)记清唯一的 SIM 差异与升级复核方法，附近的底盘规则、架构说明和 IO 注释校正引用。核对架构中模型航向实际取官方航向增量的描述。[场景表](../../docs/reference/verification-scenarios.md)写清停车断言与偏差告警。实车调参仍从标定手册进入。
- 新增路线继续通过 `AutoChecks` 定义本队预期终点，沿用停车检查。`scripts/sim` 无需知道路线、速度阈值或 Phoenix 参数。
