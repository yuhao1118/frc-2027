# 仿真目录与职责验收 · r6

[PR #21](https://github.com/yuhao1118/frc-2027/pull/21) · `codex/simulation-layout` · [r5 对照版本](https://github.com/yuhao1118/frc-2027/tree/757d7b72f7af21c55bfebe6cdc02e4ffc914ad18) · [完整目录](plan.md) · [复现命令及参数](test-plan.md)

**383 项普通测试通过。六个整车场景首轮通过四个，另外两个复测通过。** Zed 导入与重载都能找到 11 个定义。实时仿真仍有偶发丢时和采样中断，不能保证每次都能跑完。

## 导入问题的前后对照

| Zed 检查 | main 与 r4 | r5 | r6 |
| --- | ---: | ---: | ---: |
| 定义跳转 | 8/11 | 11/11 | 11/11 |
| 驾驶站包及引用错误 | 294 | 0 | 0 |
| AutoLog 重复类型诊断 | 6 | 6 | 6 |

r5 将独立库移出根工程的桌面源码目录，并对齐驾驶站包路径。沿用 r4 旧索引时，相机构造器一度跳到 Object.java，重新导入该测试工作区后恢复。[r5 原始验收](https://github.com/yuhao1118/frc-2027/blob/757d7b72f7af21c55bfebe6cdc02e4ffc914ad18/specs/20261223-simulation-layout/spec.md#5-最终结果)保留当时的 382 项测试、两张场地图和首次手动驾驶丢时 8 ms 的记录。下文按最终包名和 r6 运行结果验收。

## 开车与日志

在 macOS、WPILib 2027 alpha 7、JDK 25 下，按测试计划逐条运行 `./gradlew --offline simAcceptance`。表内是 .trae/acceptance 下的运行编号前八位，时段为机器人时钟秒数。r5 手动和通道沿用上轮样本，另四项在独立的 r5 工作区补跑。两张图均来自本次 r6 的 source.wpilog，使用 AdvantageScope 的 training 布局。

| 场景 | r5 → r6 通过样本 | r6 时段 | 预期与实测 |
| --- | --- | --- | --- |
| 手动驾驶 | 47768145 → ecb7f819 | 694947.249–694949.396 | 接管、重按和断连停车都生效 |
| 2025 通道 | 37dc1fc2 → 547be83c | 695500.071–695504.180 | x 从 6.700 到 10.499 m，y 保持 2.500 m，无碰撞，停车通过 |
| 标准双 8 | 3f021ec3 → debd1eac | 695358.201–695376.123 | 1,722 帧，车身离目标最远 9.1 cm，定位最大误差 11.0 cm，终点主动停车 |
| 左前镜头遮挡 | e3d00dff → d5cd2fdc | 694978.954–694981.422 | 左前 12 帧无解，随后恢复。右前和后方各接纳 41/41 帧 |
| 配电跨模式 | 70dfe459 → 8878acbf | 694986.882–694987.532、694988.262–694989.902 | 自动取消后从 0.974 m/s 停稳，重新驾驶时延续原电量，能量与有效性检查通过 |
| 被推上坡 | 836f14bc → 51e21bf3 | 695014.978–695020.921 | 5,950 步，三次四轮同时离地，最长 177 ms，回平后停车。开局前丢时 21 ms，活动期通过 |

![双 8 运行中，机器人正绕中间的桩](assets/r6-double-eight.png)

双 8 在 695366.320 s 的画面。青线是机器人提供的路线。场地只提供实体与摆位。跟随误差由日志里的车身真值与当时的目标计算。

![坡顶处前后轮都已离开坡面](assets/r6-ramp.png)

飞坡在 695017.010 s 的侧视图。物理时钟 22.655–22.831 s 四轮同时离地。**这个场景验的是运动与观测。** 碰撞后定位误差峰值 65.6 cm，误差超过 10 cm 时仍有 1.131 s 允许精确对位，落地后 1.325 s 才稳定回到 3 cm 内。定位策略本轮未调整。

### 失败与复测

- 通道 a652f00b、89794f70 在活动期间分别丢时 6 ms、258 ms，原断言均拒绝。第三次通过。r5 同参数补跑 8dfcb90c 通过。
- 双 8 首轮 7c7a8aef 的相邻非空里程计样本时间为 694972.660 和 694973.510 s，间隔约 850 ms。[定位器](../../src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java)在超过 100 ms 无新样本时判不可用。694972.764 s 起定位失效，694973.425 s 自动报 POSE_UNHEALTHY。设备仍报连接，日志不足以确定采样间断的根因。
- 第二次 5e6b8da0 因时钟不一致失败。其后 debd1eac、fbe14bc5、0fae68b4 连续通过，车身距目标最大值依次为 9.1、10.7、10.2 cm。r5 的 4a4f51e0 开局前有 500 步溢出，活动期间没有新增。补跑 3f021ec3、43e2242c 均通过且没有溢出。前后未改代码、输入或阈值，无法据此排除偶发回归。

### 日志是否还能直接用

用仓库 wpilog_query 读取六对文件。逐一比对 RealOutputs/Simulation 下的名称和类型，前五组各 210 个，带碰撞车的飞坡 238 个，均无差异。核对写出代码和场景断言，轮序仍为 FL、FR、BL、BR，转角和滚动角为弧度，供电为伏，曝光沿用各镜头时刻。飞坡日志中 Physics/Time、Azimuth、WheelAngle、GroundTruth3d 和 Battery/DeliveredVolts 在 r5 各写出 2,685 次，在 r6 各 2,688 次。逐步时间和滚动角数组在各自运行内也同频。实时运行时长和重复值压缩会影响记录条数。

## 下次改哪里

[旧提案对照](research.md)与实际 46 个生产 Java 文件核对完成。检查 18 个仿真包的内部导入关系，未发现环。跨包可见性和调用方向如下。

| 需求 | 实际入口和新增跨包访问 | 仍然隔离的部分 |
| --- | --- | --- |
| FR-5 车型 | CombatASimulation 调用 WorldAssembly.build、PhysicsLoop 的启动、快照和关闭。车梁高度查 ChassisAssembly.build，电机方向查 MotorWiring | 车型服务保留 java 与 resources。建场、摆车校验细节留在 world |
| FR-6 观测 | PhysicsLoop 的 Sample、Batch、Snapshot 供入口和日志读取。InstalledCameras.Observer 由 CameraLog 实现。入口调用场地、世界、电源、撞车日志 | 安装代码不导入日志。车轮观测集中到包内 ChassisLog。轮组动画没有列入这次改动 |
| FR-7 设备 | OnboardPower 调用 PhoenixLoads.connect/read 和 PowerPanel.publish。InstalledCameras 调用两种镜头的 add、update、close，左前偏移在安装层 | 每批每个电机只读一次供电电流。四个 SDK 包互不导入，未新增设备依赖 |
| FR-8 场地 | Practice.build 调用 ArenaLayout 的 perimeter、ramp、markCircle、markLine、disk。坡参数在 Obstacles，起点在 PracticeStart。加赛季查 seasons | 通用布局不导入地图。改双 8 速度仍从机器人部署资源和自动入口找 |
| FR-9 物理 | ChassisSpec.grip、BrushTire.loaded 与 Force 供 physics 使用 | 直接操作引擎的 SwerveChassis 与包内 MujocoTireContacts 留在 physics。JNI 和缓冲不外露。HardStopSim 仍供无内置限位的机构参考 |
| FR-10 导航 | 从根导航、架构、仿真 README 和设备规则走读到上述文件。同步场地说明、资产出处和历史链接 | 驾驶站年度脚本保留。比赛 Java、控制、轨迹、三维资产和物理参数未改。外部源码使用者需要更新导入并重编译 |

## 构建、编辑器与交付

- **普通测试**　清理根项目和独立库后执行 `./gradlew --offline spotlessCheck :simulation:check :simulation:passage build simChecks compileSimtestJava`。机器人 303、独立库 74、驾驶站 6，XML 中零失败、零跳过。对照 r5 测试方法无删除，新增软桩与两种封路占地检查。覆盖四图、硬限位、重复接线、失败关闭、恢复 HAL、混装相机和倾斜投影。普通测试的 VisionRig 改用实际装配，混装时 Limelight 的测试种子改为按相机名叠加，不再受前面 PhotonVision 镜头数量影响。整车的种子规则未改。未逐个注入厂商内部异常。
- **边界**　正式 jar 未包含桌面实现、服务注册、练习场及练习路线。桌面服务仅登记 combata.CombatASimulation。独立示例通过。传感器和日志共用同一批车身姿态。
- **Zed**　1.33.0，Java 扩展 6.8.30，JDT LS 1.64.0。首次导入与重载分别 11/11。窗口中用 F12 复核 ExposureCamera 构造器、ArenaLayout.mark 和 RobotContainer.SimHardware。驾驶站包错误为零。仍有 6 条基线已有的 AutoLog 重复类型诊断，涉及 bin 与 build 两处生成目录。
- **范围**　按已确认的 r6 实施，未恢复主动防守、独立判分或原地重启。VS Code 和 IntelliJ IDEA 未安装，按约定跳过。未验外部 DS、实体手柄、实车及完整 REPLAY。合并状态见页首 PR。
