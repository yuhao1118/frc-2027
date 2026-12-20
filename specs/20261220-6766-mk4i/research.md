# 标定依据

- **轮位与方向**。现场按车头确认轮位，结合 Tuner 清单和逐轮点测核对电机与编码器配对。轮面与车身前后轴平行，轮旁大锥齿轮朝车身纵向中心线。根据静止读数和设备原有磁偏置计算最终偏置，再用已知逆时针位移核对读数方向。程序只应用一次磁偏置。
- **机械与增益**。现场确认 MK4i L3、两种电机、轮径和转向轴中心距。传动按轮组规格，速度为 12 V 理论值。[参数表](spec.md) 采用实车驾驶时生效的 Slot 0。架空辨识未覆盖地面负载，未用拟合候选值替换闭环。质量 46.2 kg、转动惯量 10.11099365 kg·m²、摩擦系数 1.2 和转向速率上限 12 rad/s 沿用原模型。
- **设备与框架**。根据 [WPILib 兼容表](https://github.com/wpilibsuite/SystemcoreTesting#software-compatibility) 和 [Phoenix 设备版本表](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/CTR-Phoenix.md#phoenix-6-api-to-firmware) 核对 Alpha 8、Phoenix 6 26.70.0-alpha-2 与设备固件 26.70.x。生成器默认的 FusedCANcoder 需要 Pro，6766 使用 RemoteCANcoder。Phoenix 的配置方法会就地修改参数，因此装配前先复制。
- **代码基线**。核对本仓库实车基线 `106d953` 与 PR 基线 `96857d6` 的底盘、配电和生成输入。两者相关生产代码一致。轮位、方向和磁偏置均来自本车，无需引用其他车队的标定。
