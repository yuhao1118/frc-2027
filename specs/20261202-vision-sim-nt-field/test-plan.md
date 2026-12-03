# 验收计划

> 历史测试计划。功能验证保留，旧生成与自建检查要求已由 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 替代。

下面均为实施后的验收要求，不是当前通过记录。测试必须经过 NT 和真实 IO，不能只用 fake FrameObservation 证明传输已接入。

## 自动验证

| 场景 | 操作 | 可判定结果 |
| --- | --- | --- |
| NT 实际消费 | 生成已知序号的原始帧，经模拟发布，再由 VisionIOPhotonVision 读取。再次读取同一订阅队列。 | 第一次得到对应身份/时间/观测，第二次没有重复；不能通过直接调用 Solver 完成此断言。 |
| 延迟 | 曝光 t=1.000 s、延迟 0.060 s，受控推进物理与系统时间。 | 1.060 s 前不可消费；之后最终可消费。capture=1.000、publish=1.060；读取可以更晚。 |
| 三相机 | 同一曝光批次让三台相机发布，记录名称、索引和序号。 | 全部保留、索引对应逻辑配置；相同曝光时间不被跨相机去重。 |
| 多标签优先 | 同一帧有合法联合解、可靠单标签和历史航向。 | 使用联合解及独立视觉航向；不会进入单标签/辅助分支。 |
| 近处可靠单标签 | 输入距离 2 m、ambiguity=0.05、可解位姿；同时提供不同的历史航向。 | 使用 SINGLE_TAG_PNP；X/Y/yaw 来自完整视觉解，independentHeading=true。不能因历史存在就进入辅助分支。 |
| 近处但歧义高 | 距离 2 m、ambiguity=0.5，距离/角度有效且有曝光历史。 | 完整 PnP 不可靠，走 HEADING_ASSISTED_SINGLE_TAG；成功辅助解不被通用 WeakSingleTag 误拒绝，yaw 不独立融合。 |
| 远处可靠单标签 | 距离 4 m、ambiguity=0.05，与同歧义的近处目标比较。 | 仍使用完整单标签及独立视觉航向；距离只增大标准差，不触发历史辅助。 |
| 无历史 | 可靠近处单标签与低质量单标签分别在无历史时交付。 | 可靠标签仍用完整 PnP；低质量标签无辅助条件则保留无解/拒绝，不接受弱 PnP 兜底。 |
| 航向辅助时间 | 通过 NT 交付低质量完整 PnP 帧，曝光航向与当前航向不同。 | Solver 查询 captureTime，辅助输出 yaw 等于曝光航向；策略为 HEADING_ASSISTED_SINGLE_TAG，independentHeading=false。 |
| 航向敏感性 | 对同一弱标签帧改变历史航向：正确、晚 60 ms、显式偏置。另对强标签做同样操作。 | 辅助位置变化符合距离/方向关系；强标签完整视觉解不受历史航向替换。 |
| 阈值边界 | 对 ambiguity=0.2 输入边界值与两侧值，并改变距离。 | 0.2 仍使用完整解，大于 0.2 尝试辅助；同一歧义在不同距离选择相同策略，没有距离切换门槛。 |
| 无效质量指标 | 交付 ambiguity=-1、不可用质量状态以及非有限基础数据。 | -1 不变成 0 或可靠单标签；有效几何+历史可尝试辅助。非有限基础几何按边界拒绝，不用辅助掩盖数据错误。 |
| 同一目标 | 无联合解但有多个目标，近/远标签都低于阈值，远处标签歧义更低。再输入歧义相同的并列目标。 | 优先选歧义更低的合格标签，判据、解算、标签数和权重对应同一 ID；并列按标签 ID 确定，不偏向近处。 |
| 原始合法性 | 输入未知标签、无目标、辅助无解或越过现有场地/高度边界的帧。 | 无目标不生成历史航向视觉测量；未能得到合法观测时明确拒绝，记录原因。 |
| 独立航向融合 | 同样的合法误差分别由可靠完整单标签与历史辅助提交；直接检查观测权重并观察融合。 | 完整单标签 hasHeading=true、yaw 使用视觉标准差；辅助 hasHeading=false、不额外融合 yaw。既有多标签初始化权限不变。 |
| 故障保持 | 分别启用丢帧、交付队列溢出、离群传感器位置。 | 丢帧与溢出有正确计数；故障观测经过 NT，位置或可见性变化可测，真值不变。是否融合遵循最新质量/权重规则，不为了让测试通过恢复残差拒绝。 |
| 真值分离 | 在同一物理位置 reset 定位，继续生成观测并更新地图。 | 物理位置和相机位置连续；只有估计对象改变。 |
| 队列边界 | 分别构造正常速率与读取停顿，核对库内部队列与应用裁剪。 | 正常速率不重复、不裁剪；溢出只报告可测的丢弃来源，不声称捕获全部 NT 丢失。 |
| 生命周期 | 同进程创建、关闭、重建装配实例。 | 没有 static 相机残留、旧待交付帧或重复地图对象；资源各关闭一次。 |
| REPLAY 装配 | 原生回放分别恢复旧帧与新增策略/指标的 Vision/Frames。 | 不创建模拟生产端与地图，不重新执行 Solver。旧 LOWEST_AMBIGUITY/independentHeading=false 保持旧语义；新策略、指标缺失默认值和过滤有明确定义。 |

NT 集成测试应隔离相机名称和订阅生命周期。优先用框架支持的时间步进、flush 与有界消息排空；不能用固定长 sleep 掩盖时序问题。记录测试使用的时间基准和本地 NT 交付方式。

## 阈值与权重验证

验证已确定的 ambiguity 判据，覆盖距离 1、2、3、4、5 m，以及不同朝向、像素误差、低/高歧义和航向偏置。相同 ambiguity 的策略选择应与距离无关，融合标准差仍随距离变化。

记录距离、原始 ambiguity 及有效性、area、标签 ID、完整 PnP 位姿误差、辅助位姿误差和选择原因；误差参考曝光时刻独立 PhysicsWorld 真值。完整单标签评估包括 XY 与 yaw，不能只看平移误差。

按距离与质量分层汇总，检查远处但低歧义的标签是否仍可靠、近处高歧义是否误用、辅助是否受航向偏置影响。SIM 的像素噪声模型不代表真实模糊；阈值初选与实车校准分别报告，不把低 ambiguity 当成实测清晰度。

默认 ambiguity 阈值为 0.2，记录配置与验证数据，不宣称通用最佳阈值。本次不增加图像面积、距离或绝对重投影误差阈值，也不要求实现多规则切换或候选选型。

## 交互 SIM

1. 用 `./gradlew run -Dfrc.sim.pose=2.5,3.5,0` 启动，连接兼容 Field2d 的仪表盘；说明实际工具、Telemetry 后端及对象路径。
2. 确认标签布局与 practice.json 一致，三台相机安装方向正确，真值、估计和可见目标都可辨认。
3. 平移、转向使标签进入/离开视场，确认可见对象在交付后更新；无目标时清空旧可见对象。
4. 只 reset 估计器，截取真值与估计分离的画面。地图不得影响控制，也不得启用第二套相机生成。
5. 保存截图及相应日志帧，说明当前对象与延迟对象各对应的时刻；报告中区分 UI 可见性与算法测试。

## 执行命令

实施后运行现有视觉、定位和物理测试，以及新增测试；新写或修改单元测试时遵守仓库适用的测试工作流。

```sh
./gradlew test --tests 'frc.robot.subsystems.vision.*' --tests 'frc.robot.localization.LocalizationTest' --tests 'frc.robot.simulation.PhysicsWorldTest'
./gradlew build
python3 tools/check_documentation.py
```

若新增测试不在上述包中，将其加入命令并在报告写明。文档校验脚本当前只扫描指定活跃文件；新增 spec 链接另行校验。

## 交付记录

报告记录分支/提交、每条命令、失败次数、修复后结果、测试统计和 UI 截图。REPLAY 使用的日志路径与字段兼容性另记；没有可用样本时写”未执行”，不写通过。实车未授权，不列入本次通过项。

## 自动覆盖映射

| 验收场景 | 自动测试 |
| --- | --- |
| NT 实际消费 / 单次消费 | `VisionSimTest.ntRoundTripDeliversEachFrameOnce` |
| 三相机身份 | `PhotonPhysicsSimTest`（三 `cameraIndex` 互异、等时刻保留） |
| 多标签优先 / 近处可靠单标签 / 近处高歧义辅助 / 无历史 / 航向辅助时间 / 航向敏感性 / 无效质量 / 同一目标 | `FrameObservationSolverTest`（5 项） |
| 阈值边界 / 独立航向融合语义 | `FrameObservationTest.reliableSingleTagAndHeadingAssistBypassWeakSingleTagGate`、`equalTimeDifferentCamerasFuseOnceEachAndCorrelatedHeadingStaysTranslationOnly` |
| 故障保持（离群在传感器侧） | `VisionSimTest.outlierFaultOffsetsSensorPositionNotPhysicalTruth` |
| 真值分离 | `VisionSimTest.fieldMapSeparatesTruthFromEstimate` |
| 队列边界 / 生命周期 / REPLAY 装配 | 未自动覆盖（见 report.md 未验证项） |
| 交互 SIM 仪表盘可见性 | 未自动覆盖（无图形环境，需用户补截图） |
