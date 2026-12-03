# 场地验证

> 历史测试计划。场地功能验证保留，自建检查与旧生成要求已由 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 替代。

运行 `./gradlew spotlessApply build`，覆盖普通测试和代码风格。FieldTest 验证布局 JSON 往返后的全部三维标签、尺寸边界和双重镜像；现有 Vision、RobotContainer 和轨迹测试继续检查生产行为。

扫描 src/main/java，field/ 外不得出现具体场地枚举选择、硬编码场地尺寸、VisionField 或场地 Optional。现有镜像调用统一交给 FieldTransforms。

SIM 与 REPLAY 取证按 [视觉测试计划](../20261203-vision-target-logging/test-plan.md)执行，必须基于本次最终代码重新启动。
