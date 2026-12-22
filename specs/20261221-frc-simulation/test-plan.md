# 仿真验收计划

[需求](spec.md) · [运行与证据有效性](../../docs/guidance/acceptance.md) · [完整场景和启动命令](../../docs/reference/verification-scenarios.md#物理训练场) · [结果](report.md)

## 先验一辆车

- **M0**　`./gradlew spotlessCheck :simulation:check build simChecks simScenarios`。覆盖物理库、独立使用示例、普通机器人测试和驾驶站输入。反复创建、推进和释放世界，核对服务装配、原生库与部署隔离。
- **M1**　检查静止、斜刹、转舵、低抓地和离地。比对单点胎力、轮载和切向冲量。无接触时不能驱动车身，原生接触与轮胎模型不得重复施加摩擦。
- **M2**　对照有动力和无动力过坡。车身无外部接触时水平动量连续，轮轴与编码器仍能加速。落地应恢复支撑，记录定位误差与恢复时间。

## 再验整车

| 项目 | 判据与对照 |
| --- | --- |
| M3 定位与相机 | 重置估计不改变物理位姿和在途曝光。逐镜头遮挡、偏置和换权重，留出相反偏置复核。按曝光时间和接收时间区分误差 |
| M4 驾驶与路线 | GUI、DS、无人脚本采用相同初态。逐条检查七个选择、预览、轨迹、速度档、取消和受阻停车。把先回起点的 `restart` 与原地 `arena-restart` 分开验，报成功必须同时核对估计和车身停车误差 |
| M5 环境 | 三届比赛场地核对固定结构及通道。练习场上换车轮、梁高、电池和相机，场地保持不变。检查低压、限流、卸载回压和错峰。自动目标按当前跟随时相与实车模型比较 |
| M6 显示与时序 | 预热后单车连续 60 s，求解 P95 小于 5 ms，活动期间无丢时和队列溢出。NT4 与 WPILOG 按同一时间比对，关闭画面后仍可操作 |
| M7 分发与回放 | 正式、练习、正式依次构建，核对路线、静态资产和类路径。无 MuJoCo 的 REPLAY 按记录输入重算，核对调度事件和时间 |

保留无效试次、重跑和失败。真实行为失败与日志缺失、物理丢时分开记录。原始阈值、控制变量与种子见[完整试验矩阵](https://github.com/yuhao1118/frc-2027/blob/a2b740cc91483224e3d6000547e0e36c3e2e101f/specs/20261221-frc-simulation/test-plan.md#先验一辆车)。废弃的防守、判分和旧模型条款不再执行。

## 直坡与托底

按[标准场景](../../docs/reference/verification-scenarios.md#物理训练场)分别跑慢行、快速、倒车、单侧、刹车、停用和绕行。只改变梁高检查车底是否承重，轮组失去支撑时也要核对底梁与保险杠。

按 [RampStep](../../src/simtest/java/frc/robot/drive/RampStep.java) 还原 1 ms 子步。四轮及车底间隙均大于 1 mm、无支撑和其他接触，持续至少 20 ms 才算完整腾空。另记首次接地、四轮恢复、回平和停车。[ImpactChecks](../../src/simtest/java/frc/robot/drive/ImpactChecks.java) 同时核对空中电机输出、轮轴、编码距离、质心、曝光和落地后的定位误差。

## 单车与定时碰撞

### D1 入口与边界

- 运行 `./gradlew :simulation:test test simChecks simScenarios`。保留碰撞、坡前摆位和两车独立供电等测试。场景列表不含 `arena-defense`，`arena-endurance` 只描述单车。检查构建中的普通机器人和 REPLAY 依赖未改变。
- 旧的 `-Pdefender=guard`、`press`、`off` 及直接指定旧系统属性应在开局前明确失败。旧 `arena-defense` 无法选择。新启动器没有同义开关。对比 r9 与其前一版，核对撤下防守未改动比赛控制、物理参数和自动路线。
- 从 SimGUI 的 `./gradlew run -PsimInput=gui`、DS 入口和历史场地走读到装配。普通场景只装本车，自动选择仍由机器人提供。未实际接手柄或驾驶站的部分只记走读。

### D2 仍能重复撞车

分别用新日志核对下列场景，保持原有丢时、溢出、车身越界和定位恢复断言。

```sh
./gradlew simAcceptance -Pscenario=arena-contact
./gradlew simAcceptance -Pscenario=arena-contact -Pcondition=still
./gradlew simAcceptance -Pscenario=arena-contact -Pcondition=side
./gradlew simAcceptance -Pscenario=arena-ramp -Pcondition=push -Dfrc.sim.seed=6766
```

- 普通接触仍能顶住中央障碍再退开。静止对照没有测试车和车间冲量，横移与里程差均小于 1 cm。
- 侧撞车只按固定时间表运动。冲量大于 1 N·s，横移超过 2.5 cm 且大于轮程，里程差超过 2 cm。保留碰前供电隔离、定位恢复和不重置估计的原检查。
- 坡前追撞保留 `ImpactChecks` 对后车正冲量、离地、空转与落地恢复的原检查。核对动作时间、停用后撤销驱动力和重启计时，禁止给本车直接加速度或改位姿。

### D3 显示和说明

在 AdvantageScope 中用本轮日志核对训练与历年布局。移除防守目标和双车对抗页。训练布局在侧撞时能看见测试车，切回单车后没有残影。核对新旧键、接触对和引用路径，活动入口不再推荐防守命令。回看历史防守记录时使用旧版布局。保留历史报告，不把静态检查写成驾驶验证。
