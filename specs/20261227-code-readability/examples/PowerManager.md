# 电压恢复和保护降级

## 配电和整车

[PowerManager.updateProtection](../../../src/main/java/frc/robot/subsystems/power/PowerManager.java) 先处理时钟回退，重置连续计时。已生效的保护仍然有效。

1. 电压无效或低于临界值，分别记 `NO_VOLTAGE` 或 `LOW_VOLTAGE`，进入临界保护并结束本拍判断。
2. 已在保护且读数健康时，清空节电和过载计时。恢复时间满足后只恢复一级，直接返回。
3. 其余情况撤掉恢复计时。当前未处于临界保护时，再检查是否要进入节电。

`checkConservation` 同时更新两个计时器，但缺电流、过载、弱电压这三个原因有优先级。保留互斥分支可避免后面的低优先级原因覆盖前面的结果。电流不全时，不能仅凭较低的总读数恢复。
