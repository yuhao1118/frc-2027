# 开发入门

先运行有限仿真并查看日志，再修改一个模块。这样能区分输入、定位、控制和设备执行的错误，也能保留可复现的运行证据。

| 顺序 | 完整入口 | 执行者与结果 |
| --- | --- | --- |
| 1 · 编译 | `./gradlew build` | Gradle 校验格式、编译并运行普通测试；JNI 在桌面加载 |
| 2 · 复现 | `./gradlew simulateFinite -Pprofile=6766-A -Pmode=auto -Pauto=straight -Pcycles=3000` | 实际 Robot 运行固定自动，生成日志及性能摘要 |
| 3 · 查看 | `./gradlew analyzeLog -Plog=validation/fullRobot/6766-A-auto/robot.wpilog -Pout=validation/analysis/run` | 工具输出原始样本、视觉与区间统计；先确认启动 profile，再检查误差发生区间 |
| 4 · 改动 | `./gradlew test` | 修改对应模块后检查安全边界和生命周期；模型/融合改动还需 `validateSeason` |
| 5 · 比较 | `./gradlew replayRobotFinite -Plog=validation/fullRobot/6766-A-auto/robot.wpilog` | 同配置下位姿、速度和决策重算一致；源日志不被改写 |

新增机构从 [模板](../reference/module-template.md) 复制到独立包，注入配置和 IO。装配入口注册设备、命令和灯效任务；Subsystem 的硬件访问留在 IO。

模型变更运行 `exportModels`、轨迹生成和资产校验，再做两台闭环验证。只修改显示文字时做构建/格式检查即可，不重复运行整批试验。
