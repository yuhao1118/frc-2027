# 场地统一装配

> 历史 spec。场地职责约束保留，旧生成与检查要求以 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 为准。

场地原先由 RobotContainer 选择，视觉再复制成 VisionField；尺寸和变换散落在调用方。
按用户追加要求，共享一个必需的原生 Field，把具体赛季的选择、几何和变换集中在 field/。

## 1 范围

FieldAssembly 仿照 ControlsAssembly 提供静态 create，返回原生 WPILib Field。
场地与运行模式无关，无需 Mode 参数。RobotContainer 保存 final Field，并将同一对象传入 VisionAssembly。

删除 VisionField、Optional 场地和加载失败后继续运行的分支。视觉直接使用原生查询接口，场地原点保持蓝方坐标；消费者不得修改布局。没有旧接口、兼容层或补值。

## 2 职责

| 位置 | 职责 |
| --- | --- |
| FieldConstants | 布局选择、蓝方练习点；尺寸不重复写常量 |
| FieldAssembly | 从所选布局创建原生 Field，加载错误直接使启动失败 |
| FieldGeometry | 从布局取得标签 ID 集合，按布局尺寸判断边界 |
| FieldTransforms | 练习点与联盟轨迹转换，保留现有 mirrorY 行为 |
| RobotContainer / Vision | 装配与消费共享对象，具体赛季逻辑由 field/ 提供 |

以后更换机器人运行所用的场地布局、目标点和变换约定，只需改 field/。Choreo 路线等部署资源仍需按新场地重新制作，不属于 Java 场地封装。

例如，前左相机检测到 Tag 25 后，读取端记录 ID，Vision 用共享 Field 查询该标签的完整三维位姿。它不选择赛季，也不再复制标签模型。

## 3 验证

普通测试覆盖布局完整三维位姿往返、外扩边界、练习点镜像及现有视觉、自动、容器行为。扫描生产代码，场地枚举选择、硬编码尺寸和 mirrorY 调用仅允许在 field/。生成代码和厂商依赖不修改。

与 [视觉日志修复](../20261203-vision-target-logging/spec.md)一起验证 SIM 与新格式 REPLAY。实车和手动驾驶不列作本轮已验收。

## 4 状态

用户追加指令已授权，代码和普通/SIM/REPLAY 验证已完成，范围与证据见 report。

配套记录：[plan](plan.md)、[research](research.md)、[tasks](tasks.md)、[test-plan](test-plan.md)、[report](report.md)。
