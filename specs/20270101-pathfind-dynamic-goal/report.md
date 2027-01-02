# 动态单点寻路验收

本轮基于 [main 5f44eac](https://github.com/yuhao1118/frc-2027/tree/5f44eac7e5c420b83b0c2568903dac4fb87057fb)，保留 #56 的运动预测和 #55 的二维视觉观测。沿用[上游快照](../../third_party/pathplanner/README.md)与四文件动态目标补丁（+78 行、−6 行）。未改变定位、障碍余量、默认停车或场景断言。

## 调用与结束

```java
Supplier<Optional<Pose2d>> target = state::target;
var far = new PathfindToPose(bridge).withGoalPose(target)
    .withStopTolerance(Centimeters.of(3), Degrees.of(4));
var near = new DirectDriveToPose(bridge, clock).withGoalPose(target);
```

- 两者也接受 `withGoalPose(pose)`。OpMode 可以在缺少新观测时继续提供上次有效坐标，恢复后更新。显式返回空值表示没有可用目标，运行中的追踪会停车。提前退出用 Commands v3 的 `until`，取消不算成功停稳。
- 寻路中每拍读取一次，显式预览另取样。到达后停止读取目标，按最后的可达落点确认停稳。若落点为邻格，机构仍须单独核对实际工位和许可。
- `FollowPath`、`PathfindThenFollowPath` 用同一个停车配置核对路径末点。三种导航默认 1 cm、1.5°，原生终点距离取一半，航向相同。检查实测位姿、外推航向、速度 ≤0.10 m/s、角速度 ≤0.12 rad/s，连续达标 100 ms 才成功。`withStopTimeout` 仍只约束到达后的等待，默认 2 s。
- 直驱按最新目标计算 `atGoal()`，默认 5 cm、2°、0.10 m/s、0.15 rad/s，连续达标 150 ms 后保持，首次到位上限 5 s。跟随器与目标更新门槛不能超过实测容差，原有 100 ms 更新间隔不变。

## 对齐 #55

`PracticeCycleOpMode` 仍从 `getGround()` 读取同一曝光的二维中心。只把直驱调用改为 `new DirectDriveToPose(bridge, clock).withGoalPose(target::read)`。保留按需检查固定目标和记录 `Assist/FinalPose` 的逻辑。障碍更新测试也使用 `ObjectObservation`。最终构建结果见 PR 的 Checks。

## 对齐 #55 前的云端复核

[8498c13](https://github.com/yuhao1118/frc-2027/commit/8498c134f4bc1eb785d510abea246f451cdf0860) 在 Linux、JDK 25 下运行。用 `./gradlew :test -PtestTier=withSpecial` 选取[四个测试类](../../src/test/java/frc/robot/commands/drive/)，共 49 项通过，无跳过。单点 21 项、点列 11 项、直驱与驾驶辅助 14 项、移动障碍预测 3 项。覆盖来源沿用及更新目标、条件取消、停稳时停止采样、四种命令的带单位容差和直驱小幅纠偏。

```sh
./gradlew --max-workers=1 :simAcceptance -Pworld=practice -Pscenario=pathfind-cycle -Pcondition=pickup -Dfrc.sim.vision.streams=false --no-build-cache
```

- 使用现有整车入口和种子 6766。首次活动期间丢时，首个超差样本为 2 ms，作废。复测仅给 JVM 增加 `-XX:ActiveProcessorCount=2 -XX:+AlwaysPreTouch`，原判据通过，物理丢时、溢出均为零。单次通过不能排除宿主调度抖动。
- 固定点寻路 4.624 s，搜索工位的真值误差为 9.62 cm。近场视觉跟踪 1.361 s，最终退距点的真值误差为 6.4 mm。电梯升至 1.1009 m，再降至 0.2009 m。该场景验证固定目标接直驱，动态寻路由调度器测试覆盖。本轮未做实车或 Air 重录。
- [首轮 CI](https://github.com/yuhao1118/frc-2027/actions/runs/53312958389) 的 Teleop 通过，`MotorDirectionTest` 未在时限内读到五次连续稳定的 Phoenix 输出。该用例和判据均未修改。

## 前版 Air 实时时钟回归

以下为接口收敛前基于 [main 5651f5a](https://github.com/yuhao1118/frc-2027/tree/5651f5a54bd55280a0e7c5d1c07b53f2329acd98) 的历史数据。训练场固定点停车真值超过 3 cm，两版均可复现。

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
