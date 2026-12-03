# 开发入门

接到需求先核对现状，必要时运行交互仿真并查看日志。这样能区分输入、定位、控制和设备执行的错误，也能保留可复现的运行证据。

## 改动前先分类

代码、测试、文档、配置、依赖、脚本、生成资产或重构都先按 [spec 驱动开发](spec-driven-development.md) 分类。Full / Lite 在任务分支或 worktree 写齐 spec，当前版本获用户批准后实施；Fast path 说明范围、任务和理由后直接实施。

新电脑首次搭建见 [工作区搭建](workspace-setup.md)，环境依赖见 [环境与依赖](environment.md)。

## 实施与验证

以下命令从当前任务工作区执行，Windows PowerShell 把 `./gradlew` 换成 `.\gradlew.bat`。它们不替代前面的需求与 review 流程。

| 顺序 | 完整入口 | 执行者与结果 |
| --- | --- | --- |
| 1 · 编译 | `./gradlew build` | Gradle 校验格式、编译并运行普通测试；JNI 在桌面加载 |
| 2 · 复现 | `./gradlew run -Dfrc.sim.pose=0,0,0` | 交互仿真运行真实 Robot 与调度器，DS 使能后驾驶或自动 |
| 3 · 验证 | `./gradlew test` | 按已批准方案修改模块后，检查安全边界和生命周期 |
| 4 · 回放 | AdvantageKit 原生 REPLAY 模式 | 源日志原始输入由 `Logger.processInputs` 恢复，控制重算；用 AdvantageScope 查看日志 |

新增机构从 [模板](../reference/module-template.md) 复制到独立包，注入配置和 IO。装配入口注册设备、命令和灯效任务；Subsystem 的硬件访问留在 IO。

代码变化后先停止旧仿真进程，再从当前工作区重新 `./gradlew run`，不能继续用旧进程验收。IDE 直接调试 `frc.robot.Main` 前先 `./gradlew compileJava`，确认 class 产物已生成。

硬件参数改 corvus 标准输入后重新生成。物理模型变化后在官方 Choreo 更新模型并求解导出轨迹；PathPlanner 和独立仿真直接使用 Java 模型，不维护中间配置文件。技术调研方法见 [调研指南](research.md)。
