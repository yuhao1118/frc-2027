# 任务清单

## 1. 方案阶段

- [x] 按四条资产原则审计来源、调用方和现有标准工具入口。
- [x] 用户确认标准工具配置允许保留。
- [x] 用户确认删除自建检查，保留必要运行条件，并要求精简无意义参数检查。
- [x] 补查被忽略目录中的历史 Python、Java 工具和运行配置。
- [x] 形成逐文件处置、spec、plan、test-plan 与方案阶段记录。
- [x] 完成两轮文档审读，核对 204/204 文件覆盖与本轮本地链接。
- [x] 按用户要求调研 CTRE、AdvantageKit 及 254/1678/6328，修正参数来源建议。
- [x] 用户下达“执行 spec”，采用更新后的方案 A：标准生成参数进入真实 IO。
- [x] 生成常量继续遵守禁止手改的既有规则，修改标准输入后重新生成。
- [x] 用户已授权实施，工作分支为 refactor/standard-toolchain-cleanup。
- [x] 用户将轨迹范围收敛为一至两条简单测试路径；本次保留 straight / arc，赛季路线开题后自行设计。

## 2. 参数与代码

- [x] 按 CTRE 选择落实唯一参数来源及 A/B 设备构造。
- [x] 删除 SwerveSimulationConstants 生成模板；共享参数由有效标准来源投影为普通 Java 模型，不重复手抄。
- [x] 删除三个 Config 的 json/fromJson 与固定配置扫描；删除仅服务旧模块重建的硬件字段，保留有实际用途的数据与集合不可变性。
- [x] 删除 VisionConfig.Camera 的恒定 backend 字段并更新全部调用方。
- [x] 删除 LightColor、LightEffect、FrameObservation 的重复构造检查。
- [x] 精简 DriveIOSim 采样构造参数和 PhysicsWorld 的内部固定形状/步长检查。
- [x] 将相机去重统一在 Vision，移除 Localization 第二份来源时间表。
- [x] 同步实际链路测试，保留设备质量、reset/history、禁用、取消、租期和异常释放行为。

## 3. 生成与构建

- [x] 官方应用保存项目模型，按标准格式填写 straight / arc 路点并由官方 CLI 求解；核对单位与菜单，删除其余旧资源和 OpMode。
- [x] ChoreoLib 实际装载两条官方输出；整条执行与末端 settle 在原生闭环中均为 SUCCESS。
- [x] 删除假 Choreo 生成脚本、ModelExport、导出任务、无用 ChoreoVars。
- [x] 删除自定义模型文件和无人读取的 practice.json。
- [x] 删除三个 tools 校验脚本、PhoenixSmoke、自建 Checkstyle 及构建入口。
- [x] 删除 packageSystemCore 和追加的 generation/scripts/tools JAR 备份。
- [x] 清理失效的 JVM 参数透传和 JUnit 标签排除。
- [x] 核对 VisionRuntime 中必要 Java/JNI 依赖，没有可删重复，保留配置。
- [x] 根据剩余脚本调整 Ruff 与格式化范围。

## 4. 文档与历史资产

- [x] 更新活跃工程文档，移除哈希、配置恢复、自建生成及检查要求。
- [x] 标明旧任务方案已被本次资产规则替代；保留当时事实。
- [x] 迁移纯可读性报告、统计与图片到 `.trae`，修正有效引用。
- [x] 删除旧 capture_after.py。
- [x] 删除被忽略目录中的三个 Python 工具、四个 Java 探针、探针 class 与旧 classpath。
- [x] 保留原始日志、截图及结果，不重算或改写旧数据。
- [x] 完整 inventory 204 项逐一处置，无重复或遗漏；13 项归档各有一份副本。

## 5. 验收

- [x] 标准 Spotless 与 build/JUnit 通过：本轮 51 tests、0 failures、0 errors、0 skipped。
- [x] 新进程 SIM 启动；原生 DriverStationSim 驱动两条路线均成功，逐相机三维标签与灯效状态可用。
- [ ] Real DS 手工菜单使能两条路线：工具操作未生效，未写成通过；AdvantageScope 本次日志 3D 显示已核对。
- [x] 重复帧只发布、融合一次；reset 前曝光和无历史观测继续拒绝，普通测试通过。
- [x] 两次完整原始日志由 AdvantageKit 原生 REPLAY 重算，均为 SUCCESS，EOF 周期差异如实记录。
- [x] 新轨迹跟踪、定位、终点、稳定停车与使能周期目标已重新测量，均在目标内。
- [x] report 记录本轮运行证据、旧资产失败与中止、桌面限制及未测范围。
