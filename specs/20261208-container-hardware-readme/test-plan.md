# 测试计划

## 1. 普通测试（桌面，agent 自跑）

| 用例 | 文件 | 验收 |
| --- | --- | --- |
| Config 无 commissioned、B 同型 | `RobotIdentityTest` | `DriveConfig.combatA/B` 无 commissioned 访问；A KrakenX60/5.12；B KrakenX60/46.2/10.11099365/5.12，几何来自 TunerConstants12429；LightsConfig 无 commissioned |
| 容器绑定不回归 | `RobotContainerTest` | 默认驾驶/锁轮优先级/朝向重置/红方视角（DS 设红）/自动占底盘/禁用停车 + 容器原生联盟 unknown→红→蓝→unknown + 未知联盟按住对位持续停车/释放恢复默认驾驶 全 PASS；autoFactory.command("Hold") 仍占底盘 |
| 手柄读取（r3 改写） | `DriverIOGamepadTest` | `DriverStationSim` 驱动 HID：轴取反映驾驶员坐标系、按钮/dpad、无可用轴/按钮时 disconnected；联盟不在 IO 边界记录 |
| 灯效仲裁不回归 | `LightsTest` | 分区/租期/释放/动画清理/断连恢复/WithLights 释放 4 用例 + 常驻续租/联盟色白红蓝/健康优先级 1 用例全 PASS；installPersistent 不破坏现有 winner 语义 |
| 自动跟随不回归 | `FollowTrajectoryTest` | straight 跟随 SUCCESS；联盟供应者改 `Optional.of(Alliance.BLUE)` 后断言不变；未知联盟拒绝启动不重置原位姿、红方按官方 mirrorY 重置起点 |
| 对位辅助不回归 | `DriveAssistTest` | settle/timeout/held/manualOverride/heading wrap 4 用例全 PASS |
| 生成标定恢复 | `TunerConstants6766GainsTest` | A 标定值（steer kP100/kD0.5/kS0.1/kV2.501277226446281；drive kP0.15965973333333333/kS0.2568625/kV0.12205576154074074/kA0.008675472213333334；5.12）通过 |

## 2. 构建与格式

- `JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk ./gradlew spotlessApply build` 成功，**r3 收尾：89 测试 0 失败 0 skip**（独立解析 `build/test-results/test/*.xml`：19 套件 89 测试，failures=0 errors=0 skipped=0）。日志 `/tmp/frc-container-hardware-readme-alliance-r3-final-build.log`。`git diff --check` 干净；全仓无 `frc.sim.alliance`/`controls::alliance`/DriverIO 联盟字段残留。（r2 基线 85 测试，r3 删 2 旧联盟用例、加手柄读取 3 用例 + 容器原生联盟 1 用例 = 87；收尾补 2 条用例 = 89。）
- `git show HEAD` 与重生成后 `TunerConstants6766.java` diff：无差异（A 物理/轨迹不变）。Choreo 轨迹无 diff；`swerve.json`/`swerve-b.json` 除 `team_number` 外相等；A/B `.raw` 逐字节相同、`.java` 仅类名不同。

## 3. SIM/REPLAY 与桌面操作（r2 历史 / r3 协调者已实跑）

**r2 已取证（联盟仍在 DriverIO 快照时的结果，仅作历史参考，不沿用作 r3 验收）**：
- SIM 启动：`HALSIM_EXTENSIONS=<ds_socket 绝对路径> ./gradlew run -Dfrc.sim.pose=2,2,0`，stdout 确认 `DriverStationSocket Initialized`/`Successfully loaded extension`/`Robot program startup complete`，NT 5810 发布成功。日志 `logs/akit_26-12-09_00-37-34.wpilog`：元数据 SIM，`/Driver/AllianceKnown=true`/`RedAlliance=false`（r3 后这两个键不再存在，联盟改由框架 `/DriverStation/AllianceStation` 记录），`Drive/Request=Idle`，`GroundTruth=[2,2,0]`，`FusedPose` 172 样本末值 `[1.9992451,2.0003689,2.13e-05]`；Lights onboard `health-warning`→`base-alliance`(SOLID 蓝)。
- REPLAY：`AKIT_LOG_PATH=<源日志> ./gradlew run`，exit 0 `BUILD SUCCESSFUL in 9s`，产物 `_replayed`。SDK 比对：14 个 `/Driver` 字段时间戳与值完整相同；源 `FusedPose` 3834 / 回放 3833 共同 3833 全一致 `max_component_error=0`；基础灯效 5 个渲染变化校验 0 失败。

**r3 协调者已实跑（联盟改原生 `MatchState` 入口后的实际结果）**：
- SIM：stdout `/tmp/frc-container-hardware-readme-alliance-r3-sim-run.log` 确认 ds_socket `Successfully loaded`、`Robot program startup complete`；真实日志 `logs/akit_26-12-09_11-58-45.wpilog`。NT `/tmp/frc-container-hardware-readme-alliance-r3-sim-nt.json`：原生 `AllianceStation=0` UNKNOWN 全字段 `exists=true`/`time_ns` 非 0；`ForwardDirection=0`；Lights `base-alliance` SOLID 白常驻三来源在；`Drive/Request=Idle`；`GroundTruth=[2,2,0]`；`FusedPose` 持续更新。SDK `/tmp/frc-container-hardware-readme-alliance-r3-sim-check.json`：`/Driver` 12 手柄字段、旧 `AllianceKnown`/`RedAlliance` 均不存在；NativeDS 状态 unknown、两基础灯效变化均白色 `matches=true`、驾驶前方 0rad 误差 0。不把未知兜底为蓝。stdout 有 loop watchdog/CAN stale 提示，未改模型/依赖；仅验收启动与联盟，不宣称 100Hz 时序全过。
- REPLAY：stdout `/tmp/frc-container-hardware-readme-alliance-r3-replay-run.log` exit 0 `BUILD SUCCESSFUL in 10s`，源 `logs/akit_26-12-08_14-24-58.wpilog`，产物 `logs/akit_26-12-08_14-24-58_replayed.wpilog`。SDK `/tmp/frc-container-hardware-readme-alliance-r3-replay-check.json`：原生 DS records 与源逐字相同 `(2775533747634000,0)`/`(2775586211474000,1 RED_1)`/`(2775595811455000,4 BLUE_1)`；12 手柄字段全同；`ForwardDirection` 0→π→0 逐项误差 0；灯效 5 变化白红蓝 `matches=true`；源 FusedPose 3834/r3 回放 3833/共同 3833 全同 `max_component_error=0`；与 r2 回放 3833 样本全一致。回放 Driver 表保留源旧 `AllianceKnown`/`RedAlliance` 列是 AdvantageKit 保留源表的原生行为，生产 DriverIO 已不读取，不新增兼容代码；只有新 SIM 录制 Driver 表为 12 列。

交互四场景未验收（工具阻塞，非 DS 未启动）：Computer Use `get_app_state(org.wpilib.firstdriverstation)` 报 `MAC_LOCKED_USE_NOT_READY: turn_not_registered`。DS 扩展实际已连上，但工具不能检查/操作 DS UI。straight/arc 使能、DS 红方镜像、运行中禁用停车、取消重运行、AdvantageScope 截图未完成；普通测试有对应覆盖，仍不能称 SIM 四场景已过，待桌面工具恢复后由协调者继续验收。

## 4. 未验证项（明确记录）

- 实车 CAN/固件/精度/CANdle 动画恢复：未操作真车，留设备验收。
- B（12429）实车：B 值为同型基线非实测，实车需独立标定。
- 电梯真实 IO：本就无，仍 SIM 演示。
