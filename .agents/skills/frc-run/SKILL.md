---
name: frc-run
description: 验收机器人行为、跑 SIM 看效果、生成新日志、协助人做实车或手动仿真、用原生 REPLAY 重算时使用。默认无人值守 simAcceptance，按证据交给 frc-observe。
---

# frc-run 运行与交接

先看[验收操作](../../../docs/guidance/acceptance.md)和[标准场景](../../../docs/reference/verification-scenarios.md)。开发改动遵循[开发入门](../../../docs/guidance/development.md)和[根规则](../../../AGENTS.md)。

1. 先核对[本需求的验收预算](../../../docs/guidance/spec-driven-development.md#验收预算)和已有证据。MacBook Air 通常合计 1–3 分钟，最多 5 分钟，包含之前的试跑、构建、判读和复测。只查日志直接交 [frc-observe](../frc-observe/SKILL.md)。只编译或查算法用[对应检查](../../../docs/guidance/development.md#改动后跑哪些测试)。
2. 需要新样本时，优先用 1–2 个场景覆盖多项行为。已知场景名就直接运行，如 `./gradlew simAcceptance -Pscenario=elevator`。需要查名称才跑 `./gradlew simScenarios`。启动前检查工作区、JDK、环境变量和端口。只回收自己的实例，不用 Computer Use 操作 DS 或 SimGUI。
3. 需要真车、物理按键或手动体验时按指南明确由谁连接、操作、禁用、停止和交回日志。未获授权不操作实车。验证重算时单独用同版日志运行 REPLAY，不加驾驶输入。
4. 核对退出、当次日志路径和 JUnit 结果。人工 SIM 由操作者禁用后停止。判读时把问题、启动区间和剩余时间一起交给 [frc-observe](../frc-observe/SKILL.md)。已达标就停，不按场地、起点或参数展开全部组合。
5. 报告总用时、关键结果和缺口。失败先[核对判据与需求](../../../docs/guidance/spec-driven-development.md#验收标准与需求不符时)，确有异常交 [frc-debug](../frc-debug/SKILL.md)。只在能补足必要证据且剩余时间足够时再跑。用新进程验证已改行为，到上限安全收尾，没验证的如实标明。
