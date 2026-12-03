# 改造验证计划

以下为本次实施的验证要求，实际结果写在 report。功能回归使用标准 JUnit；不再创建资产验证、哈希对比或风格检查脚本。

## 1. 标准入口

在项目 JDK 25 下运行 `./gradlew spotlessApply build`。这覆盖编译、JUnit 和标准格式化；保存完整输出到被忽略的取证目录，失败先读取第一个实际错误。

清理后的任务列表不得再出现 exportModels、verifyJavaStyle、phoenixSmoke、packageSystemCore 或追加 Checkstyle。用标准 Gradle 任务列表和代码评审确认，不建立新的自动禁用清单。

## 2. 有效测试

| 行为 | 测试入口 | 通过条件 |
| --- | --- | --- |
| 配置与装配 | RobotIdentityTest、RobotContainerTest | A/B 工厂、SIM/REPLAY 选择和未标定边界保持；删除 JSON 往返断言，不用新测试复刻已删扫描 |
| 内部物理与采样 | PhysicsWorldTest、DriveAssistTest | 100/250 Hz 按实际配置装配；固定四轮目标可执行，独立真值不读取估计器 |
| 帧质量与去重 | VisionTest、FrameObservationTest、FrameObservationSolverTest | 重复和乱序由 Vision 拒绝，同帧只交付一次；真实有限值/质量拒绝继续生效，删除只验证 solve 非空 guard 的用例 |
| 定位时间边界 | LocalizationTest 与 Vision→Drive→Localization 链路 | reset 前曝光、失联、无历史、非法批次数组仍拒绝；迁移原先直调 Localization 的来源重复断言 |
| 灯效功能 | LightsTest | 方向、颜色、动画、租期、分区和取消释放不变；仅删除负色值 guard 断言 |
| 自动算法 | GatedTrajectoryFollowerTest、FollowTrajectoryTest、DriveAssistTest | pass/settle、末端稳定到位、超时、接管和取消保持；内存官方类型样本保留 |
| 原始标签输入 | VisionTagInputsTest、VisionSimTest、PhotonPhysicsSimTest | 三维高度、相机来源、无检测清空、标准 PhotonVision 往返与 AutoLog 契约保持 |

如果采用官方 CTRE 生成来源，评审真实 IO 不再用 Java 的旧模块参数覆盖生成常量。如果采用 Java Builder，评审源码不再引用已删生成类。两种方案都要保证 SIM/REPLAY 不建设备。

推荐方案还需验证：修改有效标准来源里的轮径、传动比或模块位置后，真实配置和投影出的 DriveModel 同时反映变化，没有手抄的第二组数值。读取模型数据不构造设备，完整类初始化在桌面与 REPLAY 中实际运行确认。

## 3. 官方资产与桌面运行

从官方 Choreo 应用或自带 CLI 实际求解导出 straight / arc 两条简单路径。核对标准模型与路点输入，用项目 ChoreoLib 装载，不能仅验证 JSON 能解析。

重新启动最新代码，用 Real Driver Station 和 AdvantageScope 观察菜单与显示。以 `(2,2,0)` 设置物理初始位姿，通过原生 OpMode 验证路线，记录成功/超时/取消/故障，进度满格不算成功。Real DS 手工操作和标准 DriverStationSim 的闭环结果分开记录。

整条执行与中途门行为由算法测试覆盖，不预制复杂路线。逐相机 TagPoses 保留三维高度，无检测时清空；灯效释放及模式切换仍有效。

标准 JNI 通过桌面实际运行确认。SystemCore 依赖使用标准 GradleRIO 解析与构建证据；没有设备运行不得写成 SystemCore 或实车已通过。

## 4. 原生回放

使用本次最新代码产生的完整原始输入日志，按 AdvantageKit 原生入口重算。保持同一配置，观察定位、视觉接受决策和自动结果；需要量化时使用标准日志分析工具或 JUnit 功能测试。

不切断 WPILOG 尾部、不复用旧进程 classpath、不计算源日志哈希、不自建输出比较工具。截断日志重新采集，源日志保留原样。

## 5. 数值与报告

官方新轨迹重算后，原定目标仍用于评估：跟踪 RMS ≤8 cm、最大误差 ≤20 cm；融合平移 RMS ≤3 cm、最大误差 ≤8 cm，航向 RMS ≤1°；停点 ≤5 cm/2°。

稳定到位需速度 ≤0.10 m/s、角速度 ≤0.15 rad/s 并持续 0.15 s；100 Hz 控制 P99 <8 ms。只有实际采集结果才能填写达标。

报告分别填写普通测试、闭环 SIM、原生 REPLAY、平台和实车。没有手柄、未标定实车、没有执行的平台写明未验证。严重第三方不兼容先报告，不打补丁绕过。
