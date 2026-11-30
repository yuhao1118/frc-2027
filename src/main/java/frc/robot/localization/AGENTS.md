# 定位与视觉规则

Localization 在主线程融合原始轮组/RawHeading，再按曝光时间处理视觉。控制、历史与预测统一由此查询，不使用 Phoenix 内部位姿作为第二份融合结果。

相机单独去重，跨相机按时间排序。CameraFrame 保存完整质量/时间信息，先做帧筛选，再做历史残差判定；IMU 辅助求解的航向不能当独立视觉航向增加权重。

reset 清理旧历史和待处理观测，不移动仿真真值。历史越界/过期返回缺值；预测恒定机器人速度作 SE(2) 积分，最长 250 ms，预测输出不写回估计器。

改融合或时间逻辑运行定位/视觉测试、validateSeason、replayFinite 与完整 Robot replay。仿真误差必须比较独立 PhysicsWorld 真值。
