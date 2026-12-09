# AdvantageScope 布局

`drive.json / vision.json / auto.json` 使用 AdvantageScope 4.x 保存布局结构。导入布局后打开 `logs/` 下的 `.wpilog` 日志；场地页使用官方 2025 Reefscape welded 场地（`FRC:2025 Field (Welded)`），3D Field 可叠加 reef 结构与 AprilTag。

四种颜色对应 GroundTruth、FusedPose、OdometryOnly、TargetPose，均为固定蓝方坐标。底盘图显示速度/供电，视觉图显示残差与决定，自动图显示阶段和灯效来源。批量 harness 日志没有完整灯效/调度数据，这些曲线只在完整 Robot 日志中出现。

布局采用 AdvantageScope 原生保存格式，直接在软件中导入和调整。字段绑定按实际日志键维护，不添加版本、来源数量或 JSON 结构的项目检查器；导入与交互结果按实际运行记录填写。

三维识别线按下面步骤绑定。完整 NT 连接的计算输出在 `/AdvantageKit/RealOutputs/`；AKit 连接和原日志省去 `/AdvantageKit` 前缀，重算日志使用 `/ReplayOutputs/`。

1. 在 3D Field 中把 `Drive/FusedPose` 绑定为机器人。检查物理真值时另用 `Simulation/GroundTruth`，两者含义不同。
2. 把 `Vision/front-left/TagPoses`、`Vision/front-right/TagPoses`、`Vision/rear/TagPoses` 分别拖到该机器人下面，选择 Vision Target，命名为对应相机。
3. 分别开关三个子项，验证相机来源。标签终点来自布局 Pose3d，保留高度和旋转；没有检测目标时数组为空，识别线清除。
4. 原先绑定的二维 `VisionSystemSim-main/Sim Field/visibleTargetPoses` 子项从识别线列表移除，避免重复显示。Field2d 仍用于二维调试，估计位置直接读取 FusedPose。

检测标签的显示不表示观测已被融合接受；接受结果看 `Vision/<相机>/Decision` 与 `Drive/Vision/<相机>/Decision`。

## 机器人 3D 可视化（1778 展示模型）

`dashboards/advantagescope/assets/Robot_1778_2025/`（10 个 GLB：base `model.glb` + `model_0..8.glb`，加 `config.json`；1778-2025 公开简化模型，arm 两组真实黑轮来自 1778 原模型，薄表面条纹仅辅助观察转动，非 6766 真车尺寸模型）仅供桌面 AdvantageScope 使用，Robot runtime 不消费、不随程序部署。模型源固定 commit `217cfdb6589dd6054423131d7f218d7c9b74bc71`，原许可保留于同目录 `LICENSE.txt`。坐标与绑定规则见 [坐标、时间与配置](../../docs/reference/coordinates-config.md) 的「机器人可视化组件坐标」。

1. AdvantageScope 菜单 `Use Custom Assets Folder`，选择 `dashboards/advantagescope/assets` 父目录（含 `Robot_1778_2025/`）。
2. 在 3D Field 中把 `Drive/FusedPose` 绑定为机器人 base（带动机身移动）。
3. 把 `Robot/Components` 绑到该机器人下面，选择 component（model_0..8）。组件位姿是绝对 robot-relative，AS 以 base 位姿作父变换；base 不进 `Robot/Components` 数组。
3. 把 `Robot/Components` 绑到该机器人下面，选择 component（model_0..8，含 arm 两组真实黑轮与 intake 两个滚筒；薄表面条纹只辅助观察）。组件位姿是绝对 robot-relative，AS 以 base 位姿作父变换；base 不进 `Robot/Components` 数组。
4. base yaw 转 90° 后组件仍 robot-relative，AS 不二次 field transform；低/高位截图验收电梯随实测高度伸缩。

config 仅做 raw 网格固定坐标基准（整体 `Rz90*Rx90`，component `zeroedRotations(x90,z90)`、`zeroedPosition` 全 0）；组件 0–2 动态旋转为 identity，arm/intake/roller 的动态旋转由 `RobotVisualizer` 用记录传感器角按 parent×local 计算，config 不处理轴转。

## 道具可视化（GamePieces 字段）

`GamePieceVisualizer` 发布 field-relative `Pose3d[]` 到 `GamePieces/<key>`（如 `GamePieces/coral`、`GamePieces/algae`、`GamePieces/fuel`）。道具是场地坐标，AS 不做父变换——robot→field 由 Java 侧用 `drive::getPose` 完成。坐标约定见 [坐标、时间与配置](../../docs/reference/coordinates-config.md) 的「道具可视化坐标」。

1. 在 3D Field 中选官方 field（2025 field 含 Coral/Algae 模型、2026 field 含 Fuel 模型）；同页多类型用 2025 field，同类多件用 2026 field。
2. 在 Poses 区域拖入 `GamePieces/<key>` 日志字段（如 `GamePieces/coral`）。
3. 先点该字段左侧的 Edit field configuration 按钮，类型选 Game Piece；然后再次点同一个按钮，在菜单顶部选 Coral/Algae/Fuel 变体名称，选择即生效。key 不自动匹配模型，需手动选 Variant。
4. 多类型并存时为每个 key 重复拖入并选不同 Variant（如 coral→Coral、algae→Algae）。
5. 空数组自动清除该 key 的道具显示（清残影）；无 source 的 key 不输出任何字段。

前文三维识别线步骤使用相同前缀：源日志 `/RealOutputs/GamePieces/<key>`，重算日志 `/ReplayOutputs/GamePieces/<key>`（完整 NT 增加 `/AdvantageKit` 前缀）。
