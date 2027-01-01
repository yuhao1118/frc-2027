# 动态单点寻路验收

**构建和动态入口通过。训练场固定点停车超差，保留为评审风险。** 基线为 [b92e2b8](https://github.com/yuhao1118/frc-2027/tree/b92e2b80614ed6cec9890e1944227de3a07d6b7e)。本次未改定位、停车阈值或独立场景的判定。

## 调用与边界

```java
Supplier<Optional<Pose2d>> target = state::target;
var command = PathfindToPose.track(paths, target, clock);
```

传入场地坐标系下的位姿。策略决定目标来源和何时发车。对于团队入口，调用方应提供无副作用的读取函数，预览也可以取样。

- 库的 `pathfindToPose(target, constraints)` 和带容差、结果回调的重载沿用现有 Motion。同拍位置、朝向和障碍一起进原生寻路器。若网格暂未就绪则沿用停车处理。实测使用同步 GridPathfinder。
- 缺少首个目标时停车，没有可报告的库请求。行进时丢失目标返回 `INTERRUPTED`，结果描述最后一次请求。无路时不能把旧落点视作新落点。队伍入口分别记录 `TARGET_LOST`、`INVALID_GOAL` 或库失败原因。
- 仍须静止起步。原生 `REACHED` 后继续用实测状态核对停稳 100 ms。此时若新请求偏离最后一次请求超过 5 mm 或 1.5°，以 `TARGET_MOVED` 退出，不自行再发车。视觉抖动可能触发这一保护。机构许可仍须另查原工位。
- 保持默认停车、固定目标和既有 Command 退出语义。本次没有新增带速交接、终速参数、比赛策略或近场控制器。

## 开发与回归

- 构建从现有两个 Maven 工件切到 [上游 Java 目录快照](../../third_party/pathplanner/README.md)。导入时 29 个 Java 源文件与 MIT 许可逐文件对应原提交。检查机器人 JAR 内 55 个唯一库类及源码备份，分发包未再携带旧库。独立库改动 4 个文件，增加 78 行、删除 6 行。
- 云端 Linux 和 macOS arm64 均用 JDK 25 执行 `./gradlew build :simChecks -PtestTier=withSpecial --continue`。每个平台 313 项机器人测试、53 项仿真测试、8 项驾驶输入检查均通过，零跳过。
- [入口测试](../../src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java) 通过 Commands v3 调度器和共享网格驱动轮组请求，包含旧终点到达当拍换目标并设障、仅更新朝向、丢失与非法目标、停车时目标移动。此层手动推进传感器输入。另在项目外用上游自身构建验证原版加 3 项回归，Core、V3、V2 共 92 项及 Java 格式检查通过。[升级评估](research.md#上游适配)记录了较新版本的移植结果。

## Air 实时时钟整车验收

通过 `./gradlew :simAcceptance` 启动真实机器人程序与 MuJoCo。主循环 10 ms，seed 6766，关闭相机视频流，保留视觉检测。表中固定目标的超差值取自停车后第一处失败断言。

| 入口 | 结果 |
| --- | --- |
| `pathfind-auto`，2025 场地 | 通过。停车后最大真值偏差 2.6 mm、0.020°，估计偏差 3.4 mm，真值最小净距 0.302 m |
| `pathfind-cancel`、`pathfind-reject`，训练场 | 两项通过，包含接管、取消和拒绝发车 |
| `pathfind-auto`，训练场默认摆位 | 新版 12.4 cm，未改基线 18.5 cm，两版都超出 3 cm |
| `pathfind-auto`，训练场 `avoid` | 新版两次分别为 9.0、12.8 cm，未改基线为 12.5、14.8 cm。新版两次视觉绕障检查均通过，车间最小净距分别 0.615、0.579 m，随后停车精度检查失败 |

两版在训练场都能返回 `SUCCESS/SETTLED`，此时融合位姿已满足放行条件，物理真值仍有偏差。仅凭这些样本无法判断两版精度差异或定位根因。合入评审时应单独复核训练场定位和停稳。未进行实车、比赛或异步规划器验证。

独立实验还用同一份远场代码和 [PR 53](https://github.com/yuhao1118/frc-2027/pull/53) 的 `3edfe6a` 验证了动态目标到近场直驱的组合。两次实时整车测试通过。目标来源为模拟相机观测经投影写入的 State。演示在进入近场时结束远场命令，因此动态目标完整停稳由上述入口测试覆盖。演示代码、资产、日志均留在项目外。

云端实时物理运行遇到丢时或超时。分步时钟对照也有训练场停车偏差，不能用来评估实时性。这里的整车数值均来自 Air 的原始时钟。
