---
name: frc-run
description: 验收机器人行为、跑 SIM 看效果、生成新日志、协助人做实车或手动仿真、用原生 REPLAY 重算时使用。默认无人值守 simAcceptance，按证据交给 frc-observe。
---

# frc-run 运行与交接

先看[验收操作](../../../docs/guidance/acceptance.md)和[标准场景](../../../docs/reference/verification-scenarios.md)。开发改动遵循[开发入门](../../../docs/guidance/development.md)和[根规则](../../../AGENTS.md)。

1. 把问题写成要证明的动作、预期结果和相关边界。只查原有日志直接交 [frc-observe](../frc-observe/SKILL.md)。只编译或查算法用构建或对应测试。
2. 检查工作区、JDK、环境变量、现有进程与端口。只回收自己启动的实例。需要新行为时默认 `./gradlew simScenarios` 选场景，例 `./gradlew simAcceptance -Pscenario=elevator`。不要求人开窗口，不用 Computer Use 操作 DS 或 SimGUI。缺少场景时说明哪一步没有覆盖。按[场景分工](../../../docs/guidance/acceptance.md#增加场景或换项目)找对应的整车操作与判据，持久扩展遵循根规则。
   - 练车和调试参数从[物理训练场](../../../docs/reference/verification-scenarios.md#物理训练场)选整车场景。比较时按[证据判读](../../../docs/guidance/acceptance.md#判断训练场成绩是否有效)留存原局和复测。手动入口只用于人驾驶。
3. 需要真车、物理按键或手动体验时按指南明确由谁连接、操作、禁用、停止和交回日志。未获授权不操作实车。只在要重算已有输入时单独运行 REPLAY，不加驾驶输入。
4. 记录工作区与版本、命令和输入、PID、时间、端口、日志和 JUnit 判定。检查退出，人工 SIM 由操作者禁用后停止。改代码后重开，不用旧进程或旧日志验收。
5. 将本次路径、启动区间和判据交 [frc-observe](../frc-observe/SKILL.md)，交付时按[带图验收报告](../../../docs/guidance/acceptance.md#带图验收报告)核对报告中嵌入的 AdvantageScope 截图及其 Git 路径。受阻、证据不足和行为失败分别报告，保留每次尝试。异常交 [frc-debug](../frc-debug/SKILL.md)。
