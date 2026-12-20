# 实施设计

1. 用 [6766 输入](../../generation/ctre/swerve.json) 同步 [12429 输入](../../generation/ctre/swerve-b.json)，保留各自队号。用官方生成流程更新两套常量，复核相同的实测增益、限流和速度。
2. 两队在 `DriveConfig` 和 `PowerConfig` 中分别构造配置，参数相同，互不引用。Phoenix 装配时会修改传入的配置。在各自的副本上设置 RemoteCANcoder 和 ±12 V，SIM 只对仿真副本清零耦合比。
3. 两队使用相同的普通电压控制、X60 行走电机模型、100 Hz 里程计和 S1 上的 CTRE PDP 13。保留现有驾驶、配电保护及日志接口。
4. 撤回通用文档改动。开题后按新车实物更新相应队号的参数，再单独测试。
