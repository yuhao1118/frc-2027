# 识别线高度与来源

> 历史 spec。逐相机三维新契约继续有效，旧取证脚本与自建检查要求已由 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 替代。

当前识别线的目标被转成二维并合并，三维场景因此显示贴地目标，也无法区分相机。
本次补 Tag ID 输入与逐相机三维输出，并删除重复的 estimatedRobot 显示，保留当前独立真值仿真。

本任务按 [仓库文档规范](../../docs/AGENTS.md)维护 spec、plan、research、tasks、test-plan、report 六份文档。采用统一的新输入与输出契约，不做旧日志兼容、默认回填、双格式读取或额外兜底。

## 1 修复范围

“来源”指**哪台相机检测到这个标签**。使用当前逻辑名 `front-left`、`front-right`、`rear` 区分；不增加测量溯源系统，也不要求绿线从镜头模型的位置出发。

标签位置表示场地布局中的已知位置，保留完整 x、y、z 和朝向。它由检测到的 ID 选择，不是估计器反推的目标位置，也不是相机 PnP 求得的误差位置。

| 当前表现 | 修复后行为 |
| --- | --- |
| 目标 `Pose2d[]` 没有高度，多个相机共用一个目标数组 | 每个逻辑相机有自己的 `TagPoses: Pose3d[]`，在 AdvantageScope 中作为 Vision Target 子项挂到机器人 |

本次不改 Solver 求解策略、定位融合、物理投影、延迟队列、视频流和其他桌面验收问题；不引入新发布器、服务、线程或显示框架。已有 Field2d 继续用于二维调试。

实施中按用户追加要求，删除 VisionField，改用 RobotContainer 通过 FieldAssembly 创建的同一原生 Field。布局、几何查询和联盟转换收进 field/，具体范围见 [场地调整](../20261203-field-assembly/spec.md)。

删除 `VisionSystemSim-main/Sim Field/estimatedRobot`：估计位置直接读取 `Localization/FusedPose`。

同时清理只为该显示传递的 estimatedPose supplier、字段、构造参数和无用 imports，保留物理真值 Robot 与求解所需的历史航向依赖。

## 2 最小改法

数据只沿现有 `IO → processInputs → Vision → recordOutput` 流程走。所有 IO、组合、记录、显示与测试一次更新到同一份契约，不保留过渡接口。

### 2.1 数据与步骤

| 阶段 | 步骤 | 具体行为与交付 |
| --- | --- | --- |
| 读取 | 1 单相机快照 | `VisionIOPhotonVision` 在原有一次 `getAllUnreadResults()` 的结果中，取最后一帧的检测 Tag ID，去重并排序。使用检测目标集合，不以定位接受结果决定是否画线。 |
| | 2 多相机组合 | `VisionIOGroup` 合并两组等长数组：`tagIds` 与 `tagCameraIndices`。每个索引沿用已有 cameraOffset，指向同一份 `inputs.cameras`。 |
| 记录 | 3 记录或恢复 | 两个数组随 `Vision/Frames` 一起经 `@AutoLog` 记录。REPLAY 的空 IO 仍由 processInputs 恢复；不创建相机，也不读取仿真 Field2d。 |
| 转换 | 4 查三维布局 | `Vision` 直接使用容器装配的原生 `Field`，按输入 ID 查询完整 Pose3d，不再保留 VisionField、副本映射或兼容访问器。 |
| 显示 | 5 逐相机发布 | `Vision` 在 processInputs 后，为每个 `inputs.cameras` 条目调用 `Logger.recordOutput("Vision/<逻辑名>/TagPoses", Pose3d[])`。每周期也发布空数组，以清掉旧线。 |
| | 6 AdvantageScope 绑定 | 完整 NT：`/AdvantageKit/RealOutputs/Vision/<逻辑名>/TagPoses`。<br>AKit 连接/原日志：`/RealOutputs/...`；重算日志：`/ReplayOutputs/...`。<br>分别作为命名的 Vision Target 子项挂到同一机器人，支持独立显示/隐藏。 |

标签快照采用简单的最新帧语义：

- **有新帧**。该相机快照被最后一帧替换；新帧无目标则清空。
  - 同批次早先帧的目标不并入最新快照。
- **无新帧**。保持该相机上一次快照，避免 30 Hz 相机在 100 Hz 控制周期中闪烁。
  - 启动尚未收到帧时没有检测目标；相机断连立即清空。
- **相机独立**。一台相机更新空帧，不影响其他相机的快照。
  - 同一 Tag 被两台相机看到时，两条路径都包含它。

例如，前左和后相机都检测到同一标签时，两个 TagPoses 输出都引用布局中的同一三维位置。关闭后相机对应的显示子项，只隐藏后相机的那组线；前左相机随后交付空帧，它自己的输出清空。

### 2.2 输入输出契约

`Vision/Frames` 继续记录帧、相机名称、连接状态与丢帧计数，新增两个必需输入字段和一个逐相机输出：

| 方向 | 字段 | 类型与含义 | 约束 |
| --- | --- | --- | --- |
| 输入 | `tagIds` / `TagIds` | `int[]`，各相机最新帧检测到的场地标签 ID | 单相机内去重、排序；不同相机看到同一 ID 时分别保留 |
| | `tagCameraIndices` / `TagCameraIndices` | `int[]`，每个标签所属的相机索引 | 与 TagIds 等长、逐项对应，索引指向同一份 Cameras |
| 输出 | `Vision/<逻辑名>/TagPoses` | `Pose3d[]`，该相机检测标签在场地布局中的完整位姿 | 每周期发布；无检测时为空，保留 z 和三维朝向 |

两个输入项中，前一个名字是 Java 字段，后一个是 AutoLog 日志键；TagPoses 是 Logger 计算输出。空数组表示真实的“没有检测目标”，不用于替代字段缺失或损坏数据。

标签和相机索引的合法性沿用已有 IO/Solver 边界规则，内部直接使用已经成立的数据，不添加重复检查或错误补值。

新日志记录与 REPLAY 使用这一份契约。旧格式日志不属于本任务支持范围；不增加缺字段默认值、按版本分支、异常吞掉或兼容转换。

不从 tagCount、ObservedPose、真值位置猜测 Tag ID，也不生成默认标签位姿。相机身份和标签数据只由输入提供，显示层不再读取 PhotonVision NT 或仿真地图补数据。

### 2.3 删除估计镜像

`VisionSimProducer` 不再创建或写入 estimatedRobot，也不接收 estimatedPose。

`VisionIOPhotonVisionSim` 与 `VisionAssembly` 移除相应参数透传；不存在显示需求时不保留空 supplier 或替代镜像。

更新使用该构造参数的调用与测试，移除仅验证 estimatedRobot 显示的断言。原有曝光真值、历史航向、原始观测、定位融合和 AKit FusedPose 输出保持相同语义。

## 3 验收条件

| 场景 | 必须满足的结果 |
| --- | --- |
| 三维高度 | 所有输出 Pose3d 与所选场地布局的位置和朝向一致，布局中非零 z 的标签不被压到零 |
| 来源 | TagPoses 路径使用逻辑相机名；组合后的索引与 cameras 对应，同一标签可独立属于多个相机 |
| 最新快照 | 无新帧保持；最后空帧清空；断连清空；单相机清空不影响其他相机 |
| 拒绝观测 | 有合法场地 Tag ID 的帧即使未通过定位筛选，仍能显示检测目标；显示数据不依赖融合接受结果 |
| SIM 与实车入口 | SIM 使用实车同一读取端，增加显示不多读相机、不产生额外帧、不更改定位结果 |
| REPLAY | 使用新契约记录的日志，无相机/NT 依赖即可重建相同逐相机目标；没有第二套读取格式 |
| AdvantageScope | 当前代码重启后，三台相机的新输出能分别绑定与隐藏，线终点在实际标签高度；旧二维目标子项不重复叠加 |
| 删除估计镜像 | 新运行和新日志不再产生 Sim Field/estimatedRobot，相关显示依赖已清理；Localization/FusedPose 继续正常输出，曝光与融合行为不变 |

实车硬件和手动驾驶未在本轮验证。实现后的验收分别记录普通测试、SIM 界面和新格式日志回放，不能合写成“全部通过”。

## 4 交付与状态

状态：**用户已授权实施；标签日志、场地调整及普通/SIM/REPLAY 验证已完成，范围与证据见 report。**

标签日志涉及 `VisionIO`、`VisionIOPhotonVision`、`VisionIOGroup`、`Vision`；VisionField 已删除。

删除镜像依赖涉及 `VisionSimProducer`、`VisionIOPhotonVisionSim`、`VisionAssembly`。

自动生成的 AutoLogged 类由编译重新生成，不手改。

同步更新日志说明、视觉模块说明和 AdvantageScope 绑定指引。

配套记录：[实施顺序](plan.md)、[任务状态](tasks.md)、[测试计划](test-plan.md)、[研究依据](research.md)、[验收状态](report.md)。
