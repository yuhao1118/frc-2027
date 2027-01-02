# 选择依据

- [上游 404adf9b](https://github.com/mjansen4857/pathplanner/tree/404adf9b00f75e2d989228d23501eb82675a832a/pathplannerlib) 对应项目的 dev-1437。Core 的 `GridPathfinder.setGoalPosition` 设置待更新标志，`getPathUpdate` 入参另含朝向。只改网格位置会留下旧朝向和旧请求。选择在 Motion 里更新完整请求，继续使用原有规划器和 Commands v3 的退出回调。
- [本项目 5651f5a](https://github.com/yuhao1118/frc-2027/tree/5651f5a54bd55280a0e7c5d1c07b53f2329acd98) 每拍调度前已将障碍交给同一个同步搜索器。无需新线程或策略接口。沿用 [PR 50](https://github.com/yuhao1118/frc-2027/pull/50) 的链式配置和 [PR 53](https://github.com/yuhao1118/frc-2027/pull/53) 的目标来源。两条命令独立处理保持或退出。
- 沿用[已有三队源码核对](../20261230-native-pathplanner/research.md)中的分工。254 的 `PathfindingAutoAlignCommand` 由任务选择接入方式，1678 的 `AutoHelpers` 延迟取目标，2910 的 `AutoFactory.followThenScore` 独立检查机构条件。本次在启动后还要持续读取目标，旧版 API 不能直接替代。

| 接法 | 维护成本 |
| --- | --- |
| 原目录快照 + 根项目 sourceSets（采用） | 现有编译链已提供所需依赖。一次克隆可构建，升级时逐文件对照上游提交。Git 历史靠源提交链接和独立导入提交追溯 |
| 独立 Gradle 子项目 | 适合需要隔离发布时使用，现阶段要重复配置 WPILib、Commands v3 及依赖版本 |
| 完整子模块 + 组合构建 | 可直接查看完整上游历史，需要递归检出和维护补丁分支。还会带入未使用的原生构建、V2 和发布设置 |

原有两份 JAR 不能直接修改 Java 实现。只替换同名 class 会留下重复的类定义。

## 上游适配

对 [PR 1193 的 ccd12c2](https://github.com/mjansen4857/pathplanner/tree/ccd12c2be05328a2a1730b8ad2deb0f374568977/pathplannerlib) 实测，补丁在 `SwerveDriveConfig` 和 `PathPlannerCommands` 两处无法原样应用。该版本将 planner 绑定到 Motion，并管理命令自己的障碍矩形。移植时应沿用同一个 planner，首次建请求时设置命令障碍，更新终点时保留这组障碍，到达、失目标或异常时沿用原释放逻辑。

项目外的验证副本已跑通过 103 个 Java 用例和 Spotless。提交给上游前仍应与维护者确认空目标的回调语义、命令障碍参数和跨语言范围。队伍构建保留 dev-1437 基线。
