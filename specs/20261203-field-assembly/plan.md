# 实施顺序

先添加 FieldAssembly 并将布局选择移入 FieldConstants；去掉重复尺寸常量。
再迁移标签集合、边界与联盟变换，把原生 Field 从 RobotContainer 传入整个视觉链。

删除 VisionField 和所有 Optional 场地分支，同步调用和测试；最后执行格式、构建、文档检查和 SIM/REPLAY。
