# 6766 · 2027 起始工程

两套机器人 profile 共用 Commands v2 控制代码，包含 Phoenix 底盘、Choreo 自动、PathPlanner 约束解算、多相机定位、驾驶辅助和 CANdle 灯效。SIM 使用独立轮力物理模型，REPLAY 从原始传感器输入重新计算定位与控制。

当前配置是未标定示例。6766 对应 `6766-A`；`secondary-B` 的真实队号在 `src/main/deploy/robots.json` 填写。队号 0、未知队号及未 commissioning 的 REAL profile 不创建运动设备。

## 1. 快速运行

需要 Java 25。以下命令在工程根目录执行；本机可先设置：

```sh
export JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk
./gradlew build
./gradlew simulateFinite -Pprofile=6766-A -Pmode=auto -Pauto=straight -Pcycles=3000
./gradlew simulateFinite -Pprofile=secondary-B -Pmode=manual -Pcycles=3000
```

有限仿真运行真实 `Robot.loopFunc()`、调度器、PhotonVision、灯效及 AdvantageKit。输出位于 `validation/fullRobot/<profile>-<mode>/`，含原生 `.wpilog` 和性能摘要。自动物理真值启动位置为 `(2,2,0°)`，随后自动只重置估计器，不移动仿真机器人。

| 步骤 | 执行入口 | 程序做什么、在哪里检查 |
| --- | --- | --- |
| 1 · 构建 | 上方 `build` 命令 | Gradle 编译 Java/JNI，运行普通测试和格式检查。失败先读完整输出中的第一个错误。 |
| 2 · 自动 | 上方 `simulateFinite` 命令 | Robot 装配选中 profile，DS 使能自动，执行路径并写日志。查看 `Auto/Result`；`SUCCESS` 才表示稳定到位。 |
| 3 · 回放 | 下方 `replayRobotFinite` 命令 | Robot 恢复源日志 profile 和 DS 输入，重新运行控制。摘要比较位姿、速度、视觉决策和灯效来源。 |
| 4 · 分析 | 下方 `analyzeLog` 命令 | 工具读取指定日志，输出参数摘要、原始采样统计、视觉过滤和关键区间 CSV；实车没有真值时不会伪造定位误差。 |

```sh
./gradlew replayRobotFinite -Plog=validation/fullRobot/6766-A-auto/robot.wpilog
./gradlew analyzeLog -Plog=validation/logs/6766-A-figure8-nominal-1.wpilog -Pout=validation/analysis/figure8
```

完整回放输出同目录的 `robot_replayed.wpilog` 和 `robot-replay-summary.json`。所有回放均关闭 HAL 仿真扩展。

## 2. 手柄与自动

交互仿真：

```sh
./gradlew run -Dfrc.sim.profile=6766-A -Dfrc.sim.pose=0,0,0
```

`run` 是持续运行入口，默认物理与估计零点一致。通过 Driver Station 配置 Gamepad 0 并使能 Teleop；WPILib “Simulate Robot Code”可启用 GUI。交互自动需在启动时把真值摆到路径起点，例如 `-Dfrc.sim.pose=2,2,0 -Dfrc.auto=straight`，不能靠 reset 移动车身。

| 操作 | 行为 |
| --- | --- |
| 左摇杆 / 右摇杆 X | 场地平移 / 转向；左肩键切换机器人坐标 |
| 右肩键 | 25% 慢速 |
| 下方主按钮 | 按住 X 锁轮，优先于辅助和方向重置 |
| 上方主按钮 | 按住保持开始时的场地朝向；转向输入超过 0.15 时退出 |
| 左方主按钮 | 按住对位到练习点 `(3,3,0)`，红方按场长镜像；定位不足、接管或超时退出 |
| Start | 重置驾驶员前方参考，保持场地位姿和 IMU 原始零点 |

`Auto/Selected` NetworkTables 字符串选择下一次自动。默认 `Hold`；六类标定路径为 `straight / arc / figure8 / rotateTranslate / return / continuous`。还提供轮径标定和行走/转向正反向动态、准静态电压辨识。选择与联盟在命令开始时冻结。

## 3. 验证与回放对比

```sh
./gradlew test validateSeason
./gradlew replayFinite -Plog=validation/logs/secondary-B-continuous-nominal-1.wpilog -Pout=validation/replay/secondary-B-continuous
./gradlew replayFinite -Plog=validation/logs/6766-A-figure8-nominal-1.wpilog -PvisionScale=2 -Pout=validation/replay/6766-A-figure8-scale2
```

`replayFinite` 对批量验证日志使用显式时钟执行器；`replayRobotFinite` 对完整 Robot 日志重新运行调度器，两种日志入口各有对应比较器。相同配置检查误差 ≤1e-9；改变融合权重检查结果确实发生变化。回放只重算输出，新输出的运动效果需重新做闭环仿真。

300 次批量验证已通过：240 次标称、48 次频率对照、12 次故障场景。296 次 `SUCCESS`，4 次断连按预期返回 `FAULT`；标称最差跟踪 RMS 3.67 cm，视觉定位最差 RMS 1.06 cm、最大 3.57 cm。详情与样本范围见 [验收报告](specs/20261130-season-starter/report.md)。

![两台机器人标称自动的实测仿真数据](validation/figures/nominal.png)

## 4. 配置与生成

| 依赖 | 固定版本 |
| --- | --- |
| WPILib / GradleRIO / Commands v2 | `2027.0.0-alpha-8` / Java 25 |
| AdvantageKit | `27.0.0-alpha-7` |
| Phoenix / corvus | `26.70.0-alpha-2` / `26.70.0` |
| PathPlanner / Choreo | `2027.0.0-alpha-4.1` / `2027.0.0-alpha-3` |
| PhotonVision | `dev-v2027.0.0-alpha-2-90-g36248706`，相机端需匹配 |

```sh
python3 scripts/generate_swerve.py
./gradlew exportModels
python3 tools/generate_trajectories.py
python3 tools/verify_assets.py
./gradlew packageSystemCore
```

生成输入、corvus 原始输出、版本与校验和保存在 `generation/`。轨迹是本工程脚本按 Choreo alpha3 格式生成的保守标定路线，未经过 Choreo 求解器优化；Java `ChoreoVars / ChoreoTraj` 也由该脚本导出。正式赛季路线在 Choreo GUI 生成后需更新资产清单，并重新验证每台模型。

`packageSystemCore` 生成离线归档 `build/distributions/frc-2027-systemcore.zip`，包含程序 JAR、Java 依赖、SystemCore 原生 ZIP、deploy 资源和生成来源。此任务不连接机器人。实际部署使用 `./gradlew deploy -PteamNumber=<实际队号>`，需完成 [实车标定](docs/guidance/calibration.md)；本次未执行部署。

## 5. 开发导航

- [架构与线程边界](ARCHITECTURE.md) · [AI/开发硬约束](AGENTS.md) · [入门与新增模块](docs/guidance/development.md)
- [坐标、时间与配置](docs/reference/coordinates-config.md) · [日志契约与诊断](docs/reference/logging.md) · [调参规则](docs/guidance/tuning.md)
- [底盘](src/main/java/frc/robot/subsystems/drive/AGENTS.md) · [视觉/定位](src/main/java/frc/robot/localization/AGENTS.md) · [自动](src/main/java/frc/robot/commands/auto/AGENTS.md) · [灯效](src/main/java/frc/robot/subsystems/lights/AGENTS.md)
- [AdvantageScope 布局](dashboards/advantagescope/README.md) · [模块模板](docs/reference/module-template.md) · [迁移记录](docs/plans/migration.md)

练习场 JSON 和 AdvantageScope 的通用坐标网格均不代表 2027 官方场地。Windows/Linux Phoenix 原生烟测入口已编译，尚未在相应平台运行；实车 CAN、固件、精度和 CANdle 动画恢复仍需设备验收。
