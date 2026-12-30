---
name: frc-design-review
description: 在 FRC 项目提方案、写代码、重构、修复、改脚本或测试时做设计自查。也用于讨论目录与命名、按反馈修订、恢复开发上下文和复核实现。只解释现状、查日志、复跑场景或改笔误时跳过。
---

# FRC 设计自查

从[根规则](../../../AGENTS.md)找到模块约定。按当前问题用已掌握的设计方法，先在实际调用处试读改法。无需每次上网查书、逐项套用或另开评审。

## 提方案前

按[验收预算](../../../docs/guidance/spec-driven-development.md#验收预算)先选 1–2 个能覆盖多项需求的整体用例，估算 MacBook Air 总用时，通常 1–3 分钟，最多 5 分钟。赛题公布前优先看基础架构、功能和受影响的安全边界。说明每个硬性指标来自哪项需求，练习观测值不自动成为门槛。

从真实入口确认[现在哪里不满足需求](../../../docs/guidance/software-design.md#设计自查)。定目录前先[顺着数据流划分职责](../../../docs/guidance/software-design.md#从行为找到负责人)。涉及装配或公共入口时，对照[谁创建对象，运行时又依赖谁](../../../docs/guidance/software-design.md#谁创建对象运行时又依赖谁)。换掉一处实现，哪些地方应该不用改？沿用现有模块和原生能力，省去拟加的文件或概念，哪一步会失败？

用 [Fowler《Refactoring》](../../../docs/guidance/software-design.md#选能解释当前需求的最小结构) 试改调用。只转发就考虑 Inline Function，职责错位看 Move Function，布尔参数藏住动作选择看 Remove Flag Argument。改后能更容易看出谁做决定、谁处理失败吗？

## 写代码时

用[《Clean Code》](../../../docs/guidance/code-style.md#让名字和阅读顺序说明行为)从调用处检查意图和职责。沿正常流程读到输出。嵌套太深时，用 [Sonar Cognitive Complexity](../../../docs/guidance/code-style.md#顺着执行顺序读) 找出需要反复回看的条件，试用 Fowler 的 Guard Clauses 提前处理。按 [Oracle Java 异常处理](../../../docs/guidance/code-style.md#让失败和副作用看得见)缩小捕获范围，核对故障停车和清理。

简化已有实现时，沿原调用链确认删掉的代码承担了什么职责，找一个能区分改前改后行为的输入，判断差异是否符合需求。

若新增限制或补偿只为让某个用例通过，先[复核判据](../../../docs/guidance/spec-driven-development.md#验收标准与需求不符时)。允许用临时对照查原因，计入同一预算。只把[必要的长期回归](../../../docs/guidance/development.md#哪些测试值得提交)写进仓库。

## 收到反馈或接续开发

从点名的例子[找同类问题](../../../docs/guidance/development.md#从一处反馈找同类问题)。把采纳的意见[直接写回已有 spec](../../../docs/guidance/spec-driven-development.md#4-修正与再评审)。实质改方案或恢复上下文时，对照原要求、当前方案和实际差异，重新打开影响这次选择的规则。

## 复核实现

编译后可先[复核差异和新增文件](../../../docs/guidance/software-design.md#按最终改动复核)，范围内发现问题就修正。结构变化时，从相关公开方法和字段反查使用者，对照构造、运行和退出处，包括本次没改的调用方。

实现稳定后按[测试分级](../../../docs/guidance/development.md#改动后跑哪些测试)集中验收。接续任务沿用原结果和已用时间。核对最终差异，移除临时探针和过程测试，简述总用时、关键结果和缺口。
