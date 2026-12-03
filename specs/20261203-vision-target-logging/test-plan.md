# 修复验证

> 历史测试计划。标签显示和回放功能验证保留，自建取证和检查要求已由 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 替代。

以下是验收方法；实际执行范围与结果见 [report](report.md)。

## 1 普通验证

扩展现有视觉验证，覆盖实际输入/输出行为，不只检查键名是否存在：

| 输入场景 | 检查结果 |
| --- | --- |
| 两相机包含相同和不同 ID，另有嵌套 IOGroup | cameraOffset 正确；每个相机独立输出，数组对应不丢失 |
| 一批先有目标、最后无目标 | 最新快照为空，不保留早先目标 |
| 连续无新帧，再来空帧或断连 | 前者保持，后两者清空；其他相机不受影响 |
| 合法场地标签、重复标签，且观测被定位筛选拒绝 | 检测目标仍显示，单相机去重稳定，融合决定不变 |
| 完整新格式输入通过 AutoLogged toLog/fromLog | 来源和 ID 往返保持，各数组逐项对应 |
| 布局带非零 z 和旋转 | TagPoses 完整等于布局 Pose3d，未调用 toPose2d |
| 移除 estimatedRobot 与显示 supplier | 真值 Robot 仍可显示，相机只用物理历史生成；FusedPose 仍输出，历史航向供给不被删除 |

```sh
./gradlew test --tests 'frc.robot.subsystems.vision.*'
./gradlew build
python3 tools/check_documentation.py
```

保存完整 stdout/stderr。依赖问题阻断验证时记录首个错误与上下文，停止相关验收，不修改厂商代码绕过。

## 2 SIM 界面

代码改完后先停止已运行的仿真，确认新代码编译，再启动：

```sh
./gradlew run -Dfrc.sim.pose=2,2,0
```

在 AdvantageScope 完整 NT 连接中，把 `/AdvantageKit/RealOutputs/Vision/<逻辑名>/TagPoses` 分别绑定为机器人下面的 Vision Target。
删除原二维 visibleTargetPoses 的显示子项，保留 Field2d 的数据发布。

新运行不再发布 `VisionSystemSim-main/Sim Field/estimatedRobot`。估计机器人绑定到 `/AdvantageKit/RealOutputs/Localization/FusedPose`，确认不需要第二个 Field2d 镜像。

检查标签高度和位置对照所选场地、三台相机分别隐藏显示、空目标清空；记录新输出的实际值与界面截图。
机器人位置用于显示时明确选择 GroundTruth 或 FusedPose，避免把二者混为一条验收曲线。

## 3 新格式回放

保存新 SIM `.wpilog` 后，关闭仿真扩展与 DS 连接，按项目既有 REPLAY 入口设置 `AKIT_LOG_PATH`：

```sh
AKIT_LOG_PATH=/absolute/path/to/new-log.wpilog ./gradlew run
```

用本次实现生成的完整新日志，在同一输入周期对比 RealOutputs 与 ReplayOutputs 的逐相机 TagPoses。要求 ID、来源、位置与清空时刻一致。

新运行、新日志和 REPLAY 不产生 estimatedRobot。验收只针对新格式，不增加旧日志缺字段测试或转换流程。

上面路径由实际生成的日志替换；未选定日志前不运行命令。验收不能把实时 NT Field2d 当成回放来源。

## 4 记录标准

report 分别写普通测试、SIM GUI、新格式日志回放的命令、结果、失败次数与证据。
本轮不部署或连接实车；实车相机、手柄驾驶与既有其他桌面问题不记作已通过。
