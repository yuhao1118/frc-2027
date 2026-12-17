# 调研依据 · r1

本次是本仓库文档维护和开发流程设计。三队机器人实现对文档入口和审批模板不适用，依照[调研指南](../../docs/guidance/research.md)核对本项目。以下为 `yuhao1118/frc-2027@80fee95` 的基线。

- 根 AGENTS 第 6、7 节有读导航，docs/AGENTS 列目录与维护提示，缺少收到长期规则时的归属判断和反向验证。`docs/guidance/localization-walkthrough.md` 没进目录。保留按任务披露，补写入流程和索引。
- `docs/reference/spec-{full,lite}-template.md` 已有方案、验证和回填位置。现有 `src/main/java/frc/robot/superstructure/AGENTS.md` 规定角色，`commands/drive/DriveCommands.java` 共享驾驶计算，各辅助命令持有各自状态。沿用局部约定，通用指南解释如何选职责，避免把一个模块的文件清单套在所有功能上。
- `RobotContainer.beforeScheduler()` 在 `Drive.publishState()` 后调用 `power.update()`，`PowerState.accept` 发布等级与比例，`Drive.runVelocity` 消费。robotstate/AGENTS 的表缺这一行，架构开头也漏列。以模块维护状态清单，架构讲数据关系。另核对 `Drive.resetPose` 立即发布的例外。
- `subsystems/vision/VisionAssembly.java` 创建的 `VisionIOPhotonVisionSim` 确实存在，内部组合 `VisionSimProducer` 和实车读取端。初查误判的四处引用保留。根目录树的 CameraFrame 应对应 `FrameObservation`。定位导读写成先去重再调 frameRejection，实际 `Vision.updateInputs()` 先调 `f.rejection(field, now)` 再去重。按实际入口和顺序校正，不改视觉行为。
- `docs/guidance/environment.md` 已分三层工具，`.agents/skills/frc-setup/SKILL.md` 又手列工具与版本，均未列 ascope CLI。搭建文档另有本地 origin 断言。选清单驱动，区分桌面端、CLI、编译和单项修复。
- [上游安装说明](https://github.com/yuhao1118/ascope#安装)支持 npm 全局安装。2026-12-17 用 `npm view ascope version engines bin repository.url --json` 查到发布版 0.1.1，Node >=22.15.0。本机 `ascope --version` 为 0.1.1，`ascope doctor --json` 返回 ok、Node v22.23.2、桌面端路径和 running=false。用包的 engines 和实际 doctor 结果判定，不固化本机路径或把进程未运行当作缺装。未做全新安装和跨平台验证。
- `docs/reference/commands-v3-architecture.md` 的职责表和示例解说仍写 OpMode 子类绑定按钮，与同页初始化约束冲突。生产入口是 `RobotContainer` 构造器调用 `controls/ControlBindings.install`，`RobotOpMode.start/end` 负责根图。按生产入口校正职责与流程示例，教学用 Slide 与生产电梯分开。
- `robotstate/HealthState.update` 每周期调用但摘要按变化记录。`PowerAssembly.create` 在 SIM 选 `PowerIOSim`，`BatterySim` 只生成遥测。对照 `docs/reference/verification-scenarios.md` 补足覆盖，明确这两点不改变日志契约。
