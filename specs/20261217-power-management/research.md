# 调研 r1

- 本地 AKit-Template-Base @ 1b291b7，src/main/java/frc/robot/subsystems/power 及 RobotContainer.java：迁移 IO、预算、告警与 Drive 注册，不引入旧 edu.wpi 命令框架和无关 FollowPoint 删除。
- PowerManager.updateState 在 NORMAL 未完成消抖时每轮重置时间，10 ms 循环下持续低压也可能无法触发。改为独立连续计时。PowerAllocator 复用首个消费者底线，不能处理异构底线，按消费者计算。
- frc-2027 @ 2f53dbc，src/main/java/frc/robot/subsystems/drive/Drive.java 已将 batteryVolts 作为 generator 输入；保留该物理约束，不把预算比例再乘到电压。单底盘最大需求 120 A 小于节能预算 144 A，因此节能状态不一定限速；危急预算为 84 A。
- settings.gradle 指向 2027_alpha7，build.gradle 使用 GradleRIO alpha-8。本机该目录内已有 JDK 与 alpha-8 WPILib JAR，包含 org.wpilib.hardware.power.PowerDistribution、org.wpilib.simulation.BatterySim。未验证真实配电型号和地址。
