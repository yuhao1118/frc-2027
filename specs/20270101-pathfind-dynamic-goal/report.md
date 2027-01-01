# 动态单点寻路验收

基于 [main 5651f5a](https://github.com/yuhao1118/frc-2027/tree/5651f5a54bd55280a0e7c5d1c07b53f2329acd98)，包含 #50 与 #53。**构建和两种动态入口通过。训练场固定点停车真值仍超出 3 cm，两版均可复现。** 本次没有修改定位、障碍余量、默认停车或场景断言。

## 调用与结束

```java
Supplier<Optional<Pose2d>> target = state::target;
var far = new PathfindToPose(bridge).withGoalPose(target);
var near = new DirectDriveToPose(bridge, clock).withGoalPose(target);
```

两者都接受 `withGoalPose(pose)`。动态来源读取已发布的场地位姿，显式预览也可能取样。策略选择命令和工位许可。空目标结束本趟并停车，等待重新调度。

| 选配项 | 单点寻路 | 近场直驱 |
| --- | --- | --- |
| `withEndTolerance(EndTolerance)` | 原生到达、确认停车时新请求相对最后请求的变化。默认 5 mm、1.5° | 原生跟随器到达与重新纠偏。默认 1 cm、1.5° |
| `withStopTolerance(EndTolerance)` | 实测相对可达落点，含 100 ms 外推朝向。默认 1 cm、1.5° | 实测相对最新目标。默认 5 cm、2° |
| `withStopTimeout(seconds)` | 仅原生到达后等待停稳，默认 2 s | 不适用。首次到位期限仍为 5 s |

- 寻路从静止启动。位置或朝向改变时，同一 Motion 结合最新障碍更新路线。原生到达后停止搜索，实测速度 ≤0.10 m/s、角速度 ≤0.12 rad/s 和位姿连续达标 100 ms 才返回 `succeeded()`。期间失去目标或目标移出容差会失败。请求点和网格可达点可能不同，机构还须核对实际工位。
- 直驱不查网格。动态跟踪的更新门槛（默认 2 cm、0.5°）和跟随器容差逐项取与实测容差的较小值。更新间隔仍为 100 ms。实测容差设为 1 cm、0.2° 时，目标平移 1.5 cm 或转动 0.3° 都会重新纠偏。实测速度 ≤0.10 m/s、角速度 ≤0.15 rad/s 和位姿连续达标 150 ms 后 `atGoal()` 为真，命令继续保持。仅要求进入范围可用 Commands v3 `until`，提前退出不能视为成功停稳。
- [上游快照](../../third_party/pathplanner/README.md) 和源码构建保持不变。相对 dev-1437 的库补丁覆盖四个文件，增加 78 行、删除 6 行。未增加带速交接。空首帧没有有效请求，运行中丢失目标时库以 `INTERRUPTED` 报告最后请求，机器人侧区分 `TARGET_LOST`、`INVALID_GOAL` 和 `TARGET_MOVED`。

## Air 实时时钟回归

JDK 25 执行 `./gradlew build :simChecks -PtestTier=withSpecial --continue`，323 项机器人测试、53 项物理仿真测试、8 项驾驶输入检查通过，无跳过。JAR 含 55 个唯一 PathPlanner 类和 29 份 Java 源文件。调度器测试覆盖改位置、仅改朝向、与障碍同拍变化、无路、丢失目标、停车阶段漂移、容差与直驱保持。

以下通过 `./gradlew :simAcceptance` 启动机器人程序与 MuJoCo，seed 6766，10 ms 主循环。关闭相机视频流，保留视觉检测。固定点表中给出停车交还后首个超差采样，均为物理真值与目标的偏差。

| 训练场固定入口 | 本分支 | 未改 main |
| --- | --- | --- |
| `pathfind-auto` 默认 | 12.28、9.82 cm | 3.64、9.77 cm |
| `pathfind-auto` 加 `avoid` | 11.56、12.46 cm | 12.73、11.05 cm |

两版在训练场均有融合位姿满足条件、真值超差的情况。样本不能用于判定精度差异或定位根因。两次本分支 `avoid` 的视觉绕障检查通过，车间最小净距分别为 0.574、0.634 m。另一次 main 冷启动出现物理溢出 500 步，未计入表中。

- 2025 场地 `pathfind-auto` 通过，停车后最大真值误差 3.4 mm、0.039°。
- `pathfind-cancel`、`pathfind-reject`、`pathfind-cycle` 的 `pickup` 和 `pickup-lost` 通过。近场到位真值偏差 1.50 cm，丢失后车速为零。
- 在独立实验树用同一份命令做单次远场寻路。目标来自模拟相机经投影写入的 State。连续两次避开移动车辆，在任务区停稳并经工位复核后完成升降。实验选用 1 cm 原生、2 cm 实测位姿距离容差，角度仍为 1.5°。两次与无车对照在相同 x 处的横向差均约 43 cm。改变摆位后曾因丢失目标而停车，机构未启动。实验布置与日志留在项目外。
- 未做实车、比赛或异步规划器验证。上游升级评估见[调研记录](research.md#上游适配)。
