# 测试计划

[Full Spec r6](spec.md) · [实施任务](tasks.md) · [目标目录](plan.md)

## r6 验收

只比较相同输入、地图、参数、种子和模型。[r6 实测、失败样本和复测结果](report.md)已单列。

### 编译与普通测试

- FR-9、10　运行 `./gradlew clean :simulation:clean`，再运行 `./gradlew spotlessCheck :simulation:check :simulation:passage build simChecks compileSimtestJava`。确认独立库示例、轮胎、过坡、托底、碰撞、硬限位、母线、机器人和驾驶站测试实际运行。对照 r5 的用例，不能因改包漏跑或降低断言。JNI 与求解器缓冲不对外开放。
- FR-5、8　沿用 SimHardwareTest、WorldOptionsTest、FieldStartupTest、SeasonGeometryTest、CourseAssetTest 和 ImpactCarTest。四图边界和标签、大小、起点、软桩、两个临时阻挡、直坡轮廓、显式覆盖及非法摆位逐项核对。只允许两个定时场景装配第二台车。核对重复连接、构建失败释放、关闭重入、单服务发现。
- FR-6、7　在桌面设备测试中覆盖 PowerDistributionSimTest、BatterySimTest、MixedVisionTest、LimelightFrameAdapterTest、PhoenixSwerveTest、MotorDirectionTest。核对同一批供电、辅助负载、重复接线拒绝、HAL 复原、混装、失败释放与曝光种子。在测试装配中传入不记录日志的观察回调，仍能获取相机结果、轮组反馈和供电。检查只有 PhoenixLoads 读供电电流，安装与设备不导入日志类。避免引入独立验收框架。
- FR-1–3、10　用 `git diff -M 757d7b7`、`git status --short -uall` 核对目录、测试和未跟踪文件。用 `jar tf` 复核正式 jar 不含仿真实现、服务、练习场和练习路线。检查独立库不依赖 WPILib 或厂商，地图不依赖本队，设备不依赖车型，src/main 无控制改动。服务资源只登记 combata.CombatASimulation。

### Zed 与导航

FR-4、10　在本机 Zed 新导入和重载均检查以下 11 处定义跳转。复核曾经失败的相机构造、赛季标线、车型接口。驾驶站包名错误保持为零，不引入新的重复生成诊断，原 6 条 AutoLog 另列。不更改个人缓存、设置或关闭诊断。未安装其他 IDE 仍跳过。

1. InstalledCameras → PhotonCameraRig → ExposureCamera，PhoenixSwerveTest → PhoenixSwerve，共三处。
2. WorldAssembly → SeasonGeometry → Rebuilt.build → ArenaLayout.mark，Practice → Obstacles.BUMP，共四处。
3. OnboardPower → PowerPanel 和 PowerBus，CourseScenarios → PracticeStart，CombatASimulation → RobotContainer.SimHardware，共四处。

再从新目录找一次车梁高度、坡几何、相机偏移和轮组观测。确认调整自动速度不进入场地，增加地图不动引擎。逐项核对 [r9 对照](research.md)，列出保留和未落实项。

### 整车与记录

FR-5–10　下列每行作为 `./gradlew simAcceptance` 参数单独运行。沿用[既有场景断言](../../docs/reference/verification-scenarios.md)，不改阈值。

| 参数 | 重点 |
| --- | --- |
| `-Pscenario=teleop` | 默认练习场、驾驶接管和断连停车 |
| `-Pscenario=course-auto -Pcourse=double-eight -Ppace=standard` | 开局摆位、机器人选路、自动跟随与停车 |
| `-Pscenario=arena-passage -PsimWorld=2025` | 历年场地分派、通道与停车 |
| `-Pscenario=arena-optics -Pcondition=blind -Dfrc.sim.vision.streams=false` | 按曝光时刻遮挡、其他镜头正常、恢复 |
| `-Pscenario=arena-power-cycle` | 停用再启动、电量与能量、逐批记录、有效性 |
| `-Pscenario=arena-ramp -Pcondition=push` | 定时碰撞车、飞坡、车轮角与车身三维轨迹 |

对比 r5 和 r6 的 Simulation 下 Run、Physics、Arena、Optics、Battery、GroundTruth 和碰撞车相关键，核对类型、单位、轮序、触发条件与更新次数。实时运行不要求逐点相同。活动期丢时、溢出和越界照旧判无效，保留首次与复测结果。在 report.md 记录命令、样本、断言与本次 AdvantageScope 证据。未变更正式控制或回放契约，不安排实车、外部 DS 或完整 REPLAY。
