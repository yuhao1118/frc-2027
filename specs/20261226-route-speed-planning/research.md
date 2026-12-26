# 为什么先处理参考轨迹

## 从真实仿真日志定位

北、南两条原始绕障轨迹在近邻弯间重复加减速。一段相隔约 0.42 m 的弯道间，参考速度先从 2.08 升到 2.83 m/s，再降到 1.67 m/s。八处主要谷值附近的跟随进度与时钟推进之比接近 1。按原点列重建 855 拍参考值，最大差小于 6 × 10⁻¹²。先改善参考，再单独观察跟随、轮速和供电。增加跟随器增益无法消除已经写入参考的谷值。

## 复用范围

- [本队历史与三队源码](../20261224-dynamic-pathfinding/research.md#本队历史与三队源码)记录了固定版本和文件。沿用 254 `ae1aa58` 的按目标选择路径、1678 `413a90e` 的执行时取位姿和 2910 `1b9e161` 的实测交接思路。三处代码没有给出这条路线的速度公式。
- 项目[锁定的 PathPlanner 版本](../../vendordeps/PathplannerLib.json)为 2027.0.0-alpha-4.1。源码中 LocalADStar.createWaypoints 提供搜索结果，PathPlannerPath.precalcValues 计算弧长和局部上限。PathPlannerTrajectory 的 forwardAccelPass 和 reverseAccelPass 读取点约束，因此降低 maxV 后要同步到 constraints。保留库的模块动力学与时间参数化，Drive 沿用 SwerveSetpointGenerator。
- 参考 [4481 的实践](https://www.chiefdelphi.com/t/auto-align-using-time-optimal-path-parameterization/509513)和[路径参数化论文](https://arxiv.org/abs/1707.07239)的可达性思想，用相邻点速度平方差与曲率估计切向、法向加速度的合成需求。按反馈响应时间与过门容差给参考留出修正空间，当前模型约 4.55 m/s 和 5 m/s²。未求解完整 TOPP-RA，也没有最优时间、连续高速自转或全程轮力可达的保证。

## 试验取舍

连续曲率候选在两条路线上的实际速度总变差为 16.02、17.72 m/s。选定方案在本次样本中起伏更小，沿用 PathPlanner 的输入和时序。[实测对照](report.md)列出计时、地图余量和供电代价。

另取 7 条参考轨迹、415 个内部节点单独去除计算。去掉前向扫描，参考总时长从 29.326 降到 29.002 s，速度总变差从 69.981 增至 76.804 m/s。去掉反向扫描，超过近似制动预算的区间从 8 增至 91。两步均保留。原生定时在削峰之后执行，无法补回削峰前遗漏的可达速度。近似模型仍有超限区间，须继续核对整车。
