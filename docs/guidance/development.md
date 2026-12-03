# 开发入门

先运行交互仿真并查看日志，再修改一个模块。这样能区分输入、定位、控制和设备执行的错误，也能保留可复现的运行证据。

| 顺序 | 完整入口 | 执行者与结果 |
| --- | --- | --- |
| 1 · 编译 | `./gradlew build` | Gradle 校验格式、编译并运行普通测试；JNI 在桌面加载 |
| 2 · 复现 | `./gradlew run -Dfrc.sim.pose=0,0,0` | 交互仿真运行真实 Robot 与调度器，DS 使能后驾驶或自动 |
| 3 · 改动 | `./gradlew test` | 修改对应模块后检查安全边界和生命周期 |
| 4 · 回放 | AdvantageKit 原生 REPLAY 模式 | 源日志原始输入由 `Logger.processInputs` 恢复，控制重算；用 AdvantageScope 查看日志 |

新增机构从 [模板](../reference/module-template.md) 复制到独立包，注入配置和 IO。装配入口注册设备、命令和灯效任务；Subsystem 的硬件访问留在 IO。

硬件参数改 corvus 标准输入后重新生成。物理模型变化后在官方 Choreo 更新模型并求解导出轨迹；PathPlanner 和独立仿真直接使用 Java 模型，不维护中间配置文件。文档或显示文字改动只做对应阅读与格式检查。
