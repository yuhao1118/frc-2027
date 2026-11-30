# 自动规则

加载前检查轨迹实际字节、生成 Java 索引、模型 SHA256 和样本约束。联盟与初始位姿策略在 initialize 冻结；REAL 未知联盟拒绝自动。

连续段 CONTINUE 不强制停车，最后 SETTLE 使用共享 DriveToPose 并单独计算 1 s 收敛期限。稳定到位包含位置、航向、实测速度和持续时间。TIMEOUT/CANCELLED/FAULT 不是成功。

AutoFactory/AutoRoutine/AutoTrajectory 提供生命周期、事件和轨迹组织；显式可回放时钟负责采样与暂停恢复。事件以原始轨迹时间去重；重复运行重置状态。

修改后检查连续速度、事件一次、暂停/取消、重复运行、两台闭环与 native replay。季节路线须经 Choreo GUI 生成及每台模型验收，当前脚本路线只用于保守标定。
