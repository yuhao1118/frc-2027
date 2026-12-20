# 标定依据

现场核对了手柄控制的实车底盘、轮位及电机方向。转向零位以轮面平行车身纵轴、大锥齿轮朝车身纵向中心线为准。根据静止读数和原有磁偏置计算每个编码器的最终偏置，按已知转向核对方向。

[参数表](spec.md) 采用实车驾驶时使用的闭环增益。两个队号对应同一台车，沿用项目原有的双队号生成入口和配电工厂。[官方生成脚本](../../scripts/generate_swerve.py) 每次生成两套常量，生成后复核标定值。

根据 CTRE 的[传感器说明](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/remote-sensors.html)和[电机控制说明](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/talonfx-control-intro.html#behavior-while-unlicensed)，无 Pro 时 FusedCANcoder 回退为 RemoteCANcoder，并产生授权故障标记。带 EnableFOC 的电压请求回退为非 FOC 换相。TorqueCurrentFOC 不支持这种回退，本车未采用。
