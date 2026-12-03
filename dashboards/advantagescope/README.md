# AdvantageScope 布局

`drive.json / vision.json / auto.json` 使用 AdvantageScope 4.x 保存布局结构。导入布局后打开 `logs/` 下的 `.wpilog` 日志；场地页使用官方内置 `FRC:Axes` 通用坐标网格，无需私有机器人模型或 2027 场地资产。

四种颜色对应 GroundTruth、FusedPose、OdometryOnly、TargetPose，均为固定蓝方坐标。底盘图显示速度/供电，视觉图显示残差与决定，自动图显示阶段和灯效来源。批量 harness 日志没有完整灯效/调度数据，这些曲线只在完整 Robot 日志中出现。

布局按 Team254 实际 4.1 保存文件与当前官方 Field3dController/SourceList 配置生成，JSON 结构及关键日志键已检查。本机未通过 AdvantageScope GUI 做人工导入验收；安装新版后可将 cone 标记改成机器人模型。

三维识别线按下面步骤绑定。完整 NT 连接的计算输出在 `/AdvantageKit/RealOutputs/`；AKit 连接和原日志省去 `/AdvantageKit` 前缀，重算日志使用 `/ReplayOutputs/`。

1. 在 3D Field 中把 `Localization/FusedPose` 绑定为机器人。检查物理真值时另用 `Simulation/GroundTruth`，两者含义不同。
2. 把 `Vision/front-left/TagPoses`、`Vision/front-right/TagPoses`、`Vision/rear/TagPoses` 分别拖到该机器人下面，选择 Vision Target，命名为对应相机。
3. 分别开关三个子项，验证相机来源。标签终点来自布局 Pose3d，保留高度和旋转；没有检测目标时数组为空，识别线清除。
4. 原先绑定的二维 `VisionSystemSim-main/Sim Field/visibleTargetPoses` 子项从识别线列表移除，避免重复显示。Field2d 仍用于二维调试，估计位置直接读取 FusedPose。

检测标签的显示不表示观测已被融合接受；接受结果看 `Vision/<相机>/Decision` 与 `Localization/Vision/<相机>/Decision`。
