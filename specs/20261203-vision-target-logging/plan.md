# 实施顺序

> 历史方案。逐相机三维输入约束保留，旧取证脚本与检查入口已由 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 替代。

方案 review 通过后，在任务分支实施以下改动。先读根及视觉/定位 AGENTS、坐标和日志约定、代码风格；按统一新契约更新生产代码和所有调用，不增旧版本路径或补值层。

| 步骤 | 落点 | 完成条件 |
| --- | --- | --- |
| 1 输入 | VisionIO / VisionIOPhotonVision | 新增 tagIds、tagCameraIndices 空数组；一次读取更新最新快照，空帧/断连清空 |
| 2 组合 | VisionIOGroup | 对每个标签偏移本地相机索引，保持数组对应和逐相机独立性 |
| 3 布局 | field/ 与使用方 | 按追加要求删除 VisionField，共享 FieldAssembly 创建的原生 Field，同步全部调用与测试 |
| 4 输出 | Vision | processInputs 后逐相机直接按输入 ID 查布局输出 TagPoses；空数组只表示无检测，不作为缺字段或错误数据替代 |
| 5 删除镜像 | VisionSimProducer / VisionIOPhotonVisionSim / VisionAssembly | 移除 estimatedRobot 及 estimatedPose 显示依赖，保留真值和历史航向；同步相关调用和测试 |
| 6 验证 | 原视觉测试与 SIM/REPLAY | 按 test-plan 覆盖清空、归属、高度、新格式日志和镜像移除；先停旧仿真，再启动新代码取证 |
| 7 说明 | 日志、视觉规则、仪表盘指引 | 删除 estimatedRobot 的现行说明，估计统一读取 FusedPose；report 区分已执行与未验证 |

不修改生成文件，不修改厂商依赖，不操作真实机器人。现有 FrameObservation 与融合结果应保持一致。
