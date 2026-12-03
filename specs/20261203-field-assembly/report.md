# 场地装配验收

> 历史验收。这里的成绩对应当时代码，旧工具结果不作为本次清理成绩；现行入口见 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md)。

用户要求的统一场地装配已完成。RobotContainer 持有必需的原生 Field，视觉装配、读取、求解、筛选与仿真均直接使用该对象；VisionField 和 Optional 场地分支已删除。

布局选择、练习点、标签集合、边界查询与联盟变换集中在 field/。生产 Java 扫描仅在 FieldConstants 发现具体场地枚举，仅在 FieldTransforms 发现 mirrorY；没有重复场地尺寸或场地加载入口。

`./gradlew spotlessApply build` 一次通过，包含 51 个普通测试、Spotless、Checkstyle 和 97 个 Java 文件的风格检查。FieldTest 验证布局三维标签往返、边界外扩和练习点双重镜像；既有视觉、底盘、自动、容器测试均通过。

最终 SIM 的三台相机保留真实高度，39,473 个回放有效输入周期一致。完整截图、输出值、比较边界和日志校验和见 [视觉修复报告](../20261203-vision-target-logging/report.md)。

更换 Java 运行所用的场地信息只需修改 field/；Choreo 路线和部署资源仍须按新场地制作。共享原生 Field 只用于查询，不修改原点。

实车与手动驾驶未执行；SIM 已停止，REPLAY 正常退出，没有提交或部署。
