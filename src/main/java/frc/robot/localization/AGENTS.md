# 定位规则

`Localization`（`localization/`）是控制位姿的**唯一来源**。它在主线程先融合原始轮组 / `RawHeading` 里程计，再按曝光时刻融合视觉。控制、历史查询和预测都查这一个估计器；Phoenix 内部位姿只作诊断，不当第二份融合结果。

## 视觉融合

- `Vision` 负责逐相机去重与乱序拒绝，跨相机按**曝光时刻**排序后交付。Localization 不再保存第二份来源时间表，只处理 reset 与历史范围。
- `FrameObservation` 保留完整质量/时间信息：先做帧筛选（标签数、歧义、场地边界、解算高度），再做时间对齐与历史范围判定；不设距离、残差、航向差、快转或倾斜门槛。标签 ID 合法性已在 IO 边界（`Solver`）校验。
- 历史缓冲由 `updateSamples` 每采样 O(1) 追加，**不在视觉融合后回填重同步**；历史查询返回处理时刻位姿（含此前视觉修正）。过期帧超出历史范围即无法融合，不另设照片年龄上限。
- 多标签与可靠完整单标签（`SINGLE_TAG_PNP`）是独立视觉航向，按各自标准差融合平移与航向；历史航向辅助（`HEADING_ASSISTED_SINGLE_TAG`）与 Constrained 地面约束解（`CONSTRAINED`）的 `independentHeading=false`，yaw 非独立观测，仅融合平移（yaw 标准差置 1e6）。多标签才能自动初始化位姿。

## reset 与预测

- `reset(pose)` 清理旧历史和待处理观测，**不移动仿真真值**（仿真真值由 SIM 启动参数决定）。
- 历史查询越界或过期返回缺值。
- 预测用恒定机器人速度做 SE(2) 积分，最长 250 ms；预测输出**不写回估计器**，只作辅助查询。

## 改动后验证

改融合或时间逻辑后，跑定位 / 视觉测试（`LocalizationTest`、`VisionTest`、`FrameObservationTest`）。仿真误差必须对官方 `SimSwerveDrivetrain` 模型参考（`Simulation/GroundTruth`），不能用参与融合的相机反过来证明融合准确；模型参考是官方理想值，不证明实车精度。
