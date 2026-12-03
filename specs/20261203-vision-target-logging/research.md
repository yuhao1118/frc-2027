# 修复依据

> 历史调研。逐相机三维显示与场地来源依据保留，旧取证脚本以 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 的清理范围为准。

## 1 用户要求

“看 event-Houston 分支的代码”；“修复下识别线丢失高度和来源的问题”；“一定不要过度设计了，简单修bug就行”；“把 estimatedRobot 删了……可以直接从 Localization/FusedPose 读取”。

最新要求：“spec 要按照仓库规范写，并落入 specs/ 目录”；“不要做任何兼容/兜底的设计，一次一劳永逸的改好”。

本任务按项目既有约定先提交本地 spec 供 review，再实施代码。

## 2 修复前根因

- `VisionSimProducer.updateFieldMap` 把各相机目标变换成场地位置后调用 `toPose2d()`，合并到一个 `visibleTargets` 列表；`visibleTargetPoses` 没有高度或相机信息。
- 修复前 `VisionIOInputs` 只有 frames、cameras、connected、droppedFrames。FrameObservation 有 cameraIndex 和 tagCount，但没有 Tag ID。
- 原 `VisionField` 只保存边界和标签 ID 集合；WPILib 原生 `Field` 已提供完整三维位置。
- `VisionIOGroup` 已通过 cameraOffset 统一帧索引；新增标签来源索引复用这一约定。

## 3 Houston 依据

读取方式为 `git show event-Houston:<path>`，固定提交 `c0e639ad01e8b6747b85162626d15e9e8f0b1573`。
本地 `origin/event-Houston` 指向 `dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7`；两者在 vision、RobotContainer、Drive 的 diff 为空。

- `VisionIOPhotonVisionSim`：`VisionSystemSim("main")`，先 update(poseSupplier.get()) 再父类读取。
- `RobotContainer`：`new Vision(drive::addVisionMeasurement, drive::getPose)`。
- `Drive.getPose`：返回 `poseEstimator.getEstimatedPosition()`，不是独立物理真值。
- `VisionIOPhotonVision`：读取未读结果，记录 tagIds 和 PoseObservation；Tag ID 是该批次观测中使用标签的集合。
- `Vision.periodic`：先逐相机 processInputs，再 tagIds 查布局生成 Pose3d[]，recordOutput 到 CameraN/TagPoses；另有接受/拒绝位姿及 Summary。

本次借用逐相机 ID→布局→三维日志流程。最新帧显示语义与 Houston 的批次集合不同：本项目要在无新帧的 100 Hz 周期保持最后快照，又要让最后空帧准确清空；不合并该周期的全部历史标签。

## 4 选定与舍弃

在既有输入对象中增加标签 ID 和来源索引两个整数数组，解决的是当前显示信息缺失。帧仍承担定位观测职责，标签快照承担显示职责，不为历史格式设计读取分支。

用户随后要求降低场地封装，将场地逻辑集中在 field/。最终删除 VisionField，直接查询 FieldAssembly 创建的同一原生 Field；调用与测试一次更新，不保留集合接口、模型副本或兼容访问器。索引和标签合法性沿用输入边界规则，内部直接使用已经成立的数据。

新格式日志是本任务唯一支持和验收对象。旧格式不做迁移，不增加默认回填、转换器或额外错误兜底。

不复制完整 PhotonPipelineResult、不为显示重跑 PnP、不新增 Summary 总表、不搬用 Houston 的 static 模拟对象，也不加入 TTL/来源注册表。
“连接正常但不再交付新帧”按最后快照显示，不宣称它代表当下仍可见；本次仅在空帧或断连时清空。

estimatedRobot 只是显示副本，其 estimatedPose supplier 从 VisionAssembly 经 VisionIOPhotonVisionSim 传入 VisionSimProducer。删除该对象并清理这段显示依赖即可，不修改用于求解的历史航向或物理真值来源。

## 5 一手材料

- [仓库 spec 规范](../../docs/AGENTS.md)、[视觉模块约定](../../src/main/java/frc/robot/subsystems/vision/AGENTS.md)、[日志约定](../../docs/reference/logging.md)。
- [当前生产端](../../src/main/java/frc/robot/subsystems/vision/VisionSimProducer.java)、[IO 输入](../../src/main/java/frc/robot/subsystems/vision/VisionIO.java)、[IO 组合](../../src/main/java/frc/robot/subsystems/vision/VisionIOGroup.java)、[场地装配](../../src/main/java/frc/robot/field/FieldAssembly.java)。
- [event-Houston Vision](https://github.com/ATOM-STORM-6766/AdvantageKit6766/blob/c0e639ad01e8b6747b85162626d15e9e8f0b1573/src/main/java/frc/robot/subsystems/vision/Vision.java)。
- [AdvantageKit 视觉模板](https://docs.advantagekit.org/getting-started/template-projects/vision-template/)、[IO 接口规范](https://docs.advantagekit.org/data-flow/recording-inputs/io-interfaces/)、[输出规范](https://docs.advantagekit.org/data-flow/recording-outputs/)。
- 本机补充材料：[完整 NT 盘点](../../.trae/specs/20261203-nt-contract/report.md)、[原桌面验收](../../.trae/specs/20261203-simulation-desktop-validation/report.md)。这些截图与采集材料留在 .trae，实施契约和一手代码依据保存在本开发目录。
