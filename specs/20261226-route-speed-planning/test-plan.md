# 测试计划

环境为 Java 25、项目锁定的 WPILib 与 PathPlanner，桌面使用 CombatA 仿真。运行前确认没有其他仿真占用端口。每局独立保存原始 WPILOG，不覆盖失败局。按[标准场景](../../docs/reference/verification-scenarios.md#动态寻路)与[验收操作](../../docs/guidance/acceptance.md)判读。

## 常规检查和回放

```sh
./gradlew --max-workers=2 :simulation:check build simChecks
./gradlew --max-workers=2 :test --tests '*RoutePlannerTest' --tests '*PathfindToPoseTest'
# log 指向原始 WPILOG 的独立副本
AKIT_LOG_PATH="$log" ./gradlew --max-workers=2 run
```

- FR-1 用两个相隔 1.2 m 的直角弯检查畅通时能修圆，中点保持运动且没有单点速度尖峰。单独删去任一步时断言应失败。固定相同搜索点和反馈，核对时间轨迹、轮组状态、采样与跟随输出。闭环单独统计参考与物理真值。
- FR-2 对照会切入禁行格的弯角，检查完整回退。按原场景检查错误目标、过期候选、定位失效和取消。超时或失败时核对当拍底盘请求。
- FR-3 在同图给出不同位置和朝向，检查旧候选被拒绝。清空草稿后核对方向、请求身份和段内范围。停车后核对重新接入、零输出和动作序号。
- FR-4 同一日志分别在两个版本用原生 REPLAY 重算。比较对应控制输出的值、时间戳与解码后的调度事件，计时和控制台单列。无配对的字段另记。回放不评价实时性能。

## 整车入口

下表中每种组合独立运行。默认使用训练世界，年度场替换 simWorld。坐标依次为米、米、度。短程加 `-Pcourse=pathfind-short`。未给起点时沿用场地默认值。

```sh
./gradlew --max-workers=2 simAcceptance -PsimWorld=practice -Pscenario=pathfind-auto -Dfrc.sim.pose=5.35,4.35,10 -Dfrc.sim.vision.streams=false
./gradlew --max-workers=2 simAcceptance -PsimWorld=practice -Pscenario=pathfind-three-post -Dfrc.sim.pose=1.20,4.00,0 -Dfrc.sim.vision.streams=false
./gradlew --max-workers=2 simAcceptance -PsimWorld=2025 -Pscenario=pathfind-season-auto -Dfrc.sim.pose=2.25,4.05,0 -Dfrc.sim.vision.streams=false
```

| 场景 | 输入 | 判据 |
| --- | --- | --- |
| pathfind-auto、pathfind-teleop | 自动北 5.35,4.35,10，南 4.65,3.65,-10，中 5,4,0。手动 9.8,4,0 | 正常绕障，停车后最大真值偏差 ≤ 3 cm，检查同步时间与整车周期 |
| pathfind-three-post | 1.20,4.00,0 | 沿指定方向过 15 门并连续自转六圈，在第 16 门稳定停车 |
| 短程 pathfind-auto、pathfind-teleop | 默认起点双入口。自动另跑 5.7,3.1,0、6.5,2.9,-10、6.1,3.3,10 | 原图与原约束，按 −45° 停车 |
| pathfind-season-auto、pathfind-season-teleop | 2024、2025、2026 各跑两项，2.25,4.05,0 | 正确选图、目标和停车 |
| pathfind-cancel | 训练 5,4,0、短程默认 | 取消、接管和模式切换撤销运动 |
| pathfind-blind、pathfind-reject、pathfind-blocked-start | 短程 2,1,180，训练 5,4,0 与 7.2,4,0 | 对应失效或拒绝原因，禁止错误运动 |
| pathfind-menu、course-auto | 菜单查训练、短程和 2025。训练固定路线加 `-Pcourse=double-eight -Ppace=open` | 保留准入、预览与固定路线运行 |

上述 25 项以外另跑 CI 的训练场 teleop。未覆盖真实手柄、实车或 Windows。监看时间包括首次与重复运行，超限须独立保留。

## r5 增量

复用上面的 pathfind-three-post 命令多次启动。用 Auto/Gates 首次变为 16 确认交付，轨迹首点须严格等于当拍融合位姿，底盘仍为 Idle。下一拍须开始跟随，启动到跟随小于 1 s。同步计时覆盖整个命令。按物理真值独立核对 15 个测量门的位置、穿越顺序与方向及终点门。展开相邻两拍的航向差，累计 2160°，误差不超过 1.5°。检查主段平移和自转、末段回正、三桩净距、禁行格余量、碰撞、14 s 总时限、30 mm 和 1.5° 停车、同步时间与整车周期。记录失败与复测。回放八门旧日志和十六门新日志，复跑实时单目标和取消。
