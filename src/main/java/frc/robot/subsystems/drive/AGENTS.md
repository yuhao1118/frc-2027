# 底盘规则

`Drive`（`subsystems/drive/`）是全工程唯一的底盘资源：所有运动请求最终走 `Drive.runVelocity`，命令通过 `requirements()` 声明占用它。Phoenix 生成的 `TunerSwerveDrivetrain` 只作设备后端，不注册成第二个 Mechanism。

## 请求如何变成轮组目标

命令给出底盘速度请求 → `Drive` 先按配置限速 → PathPlanner 的 `SwerveSetpointGenerator` 做一次离散化和转向/轮速/轮力约束 → `DriveIOPhoenix` 用 `ModuleRequest` 只下发四轮状态与轮力。

- 调用前后都不要再做一次离散化，也不要叠加第二套轮力。
- 执行的前馈以 generator 导出的轮力为准；Choreo `.traj` 里的每轮轮力只作诊断对照。
- 控制位姿只读容器注入的 `Localization`；Phoenix 内部位姿只作诊断，不当独立观测融合。

## 高频输入

Phoenix DAQ 回调把每个采样时刻的四轮位置、`RawHeading`、缓存转数和时间戳复制入队（最多 256 样本），主线程排空并记录。模块顺序固定 **FL / FR / BL / BR**，数组 sample-major 展平（每个采样时间后接四轮）。`Drive.readInputs()` 记录后调用 `Localization.addDrivetrainObservation`，把轮组批次与设备状态组成的 `DrivetrainObservation` 交给定位器；视觉观测由 `Vision` 直接交给定位器，`Drive` 不缓存观测。

- `sampleValid`：该采样位置观测是否可用于控制。
- `sampleRawValid`：该采样的缓存转数/时间是否可用于标定。
- 两者含义不同，不能混用。

## 安全边界

断连、设备重启、样本过期或定位不健康时，每周期末尾的 `Drive.stopIfUnhealthy()` 调用 `Drive.stop()` 停止输出，辅助与自动命令据此退出。每次 `stop` / `resetPose` 后 `reseed` 置位，generator 下次从实测状态重新起步。`resetPose` 同时把位姿交给 IO：SIM 的 `DriveIOSim` 把模型一起摆到该位姿，相当于把车搬过去，陀螺仪读数保持连续；实车 IO 只重置估计。

## 改动后验证

- A/B 真实 IO 直接使用各自官方 DrivetrainConstants 与 FL/FR/BL/BR 常量，不在 DriveConfig 重建硬件参数。
- 生成链只有一种官方输入：底盘身份（`swerve.json` → `TunerConstants6766/12429`）。修改输入后 `python scripts/generate_swerve.py` 重生成；官方生成结构不手改，`TunerConstants` 标定参数（增益/极速）允许人工二次标定，再生成会覆盖标定值，重生成后必须 review 核对/恢复。
- 标定增益是 `TunerConstants` 的 `driveGains`/`steerGains`，由 native `SwerveModule` 构造时读取四轮常量中的增益并应用到四模块——不在真实 IO 追加第二次 apply，不 apply 整份 default `TalonFXConfiguration` 覆盖 native feedback/inversion/电流限值。`DriveIOCombatA` 只 `super(Tuner...)` 构造；`DriveIOCombatB` 同理。SIM 复用 CombatA 的 TunerConstants6766 与原生底盘（`DriveIOSim` 继承 `DriveIOPhoenix`），REPLAY 不创建设备。
- 改物理模型（质量、轮径、传动比等）：在官方 Choreo 更新模型并重新求解；共享轮组几何只从 CTRE 产物读取。
- 改真实 IO 接口：普通桌面测试之外，还要在对应 Windows/Linux 环境及实车验收 CAN、固件与精度。

相关：[子系统 AGENTS](../AGENTS.md)（共用开发规则，本文件不复制）、[根 AGENTS](../../../../../../../AGENTS.md)、ARCHITECTURE、`docs/guidance/calibration.md`、`docs/reference/logging.md`、[CTRE 电机使用手册](../../../../../../../docs/guidance/ctre-motor-best-practices.md) · [CTRE 底盘接入](../../../../../../../docs/guidance/ctre-integration.md)。改 native Swerve 信号设频/optimize、控制请求（含 Follower/MM/FOC/timesync）或设备间依赖边界，按子系统 AGENTS 设备文档节读电机手册；改生成输入/`TunerConstants`/native 装配/`DriveConfig` 生成物投影/轮组极速/底盘标定参数回写、或同步整车物理模型，按设备文档节读接入指南或两文，方案设计前完整读。
