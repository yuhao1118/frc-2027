# 实施顺序

> 历史方案。场地装配约束保留，旧生成与自建检查要求已由 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 替代。

先添加 FieldAssembly 并将布局选择移入 FieldConstants；去掉重复尺寸常量。
再迁移标签集合、边界与联盟变换，把原生 Field 从 RobotContainer 传入整个视觉链。

删除 VisionField 和所有 Optional 场地分支，同步调用和测试；最后执行格式、构建、文档检查和 SIM/REPLAY。
