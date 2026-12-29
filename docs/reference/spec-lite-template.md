# Lite Spec 模板

用于范围清楚的局部小需求。[先找当前任务](../guidance/spec-driven-development.md#先找当前任务)。续改直接更新原目录。新任务在 `specs/YYYYMMDD-feature/` 写 `spec.md`、`tasks.md`、`test-plan.md`，不另建 plan、research 或 report。

填写实际需求后一次呈现三份文档，请用户 review 当前方案。未获确认不能标记 approved；结果在实施后回填。分类与修订规则见 [工作流](../guidance/spec-driven-development.md)。

## 1. spec.md

以下链接按复制后的任务目录编写。技术任务按 [调研指南](../guidance/research.md)保留相关证据；没有可比的 FRC 实现时注明不适用及原因。

```markdown
# <主题> Lite Spec

写明当前状态和已获用户明确批准的范围。没有确认时写待评审。
收到人或 AI 的反馈后，按[修订规则](../../docs/guidance/spec-driven-development.md#4-修正与再评审)直接更新相关正文、任务和验证，保留仍有效的约束，不追加版本记录。

## 1. 需求与边界

问题是什么，目标行为是什么，明确不做什么。写出需求来源与仍需确认的假设。

## 2. 现状与方案

涉及代码时，按[设计自查](../../docs/guidance/software-design.md#设计自查)说明现有调用哪里不满足需求、谁做决定。若要新增一层，省去它会在哪一步出问题？
按[预计结构](../../docs/guidance/software-design.md#从行为找到负责人)写明目录和具体文件名，说明入口、职责归属和最小做法。结构变化时按[目录走读](../../docs/guidance/software-design.md#先从目录找一次)简述队员的问题和同级命名先例。
涉及长期规定时写明适用范围、维护位置和任务入口。仅写相关项。
记录相关强队的仓库/commit/文件、本项目差异和采纳结论；
无相关实现时写不适用及原因。调研规则见 [调研指南](../../docs/guidance/research.md)。
说明是否影响公共接口、日志回放、模式/设备边界；超出 Lite 范围则升级 Full。

| ID | 要改变的行为 | 可判定的验收标准 |
| --- | --- | --- |
| FR-001 | 按实际需求填写 | 正常与必要边界情况的预期结果 |

## 3. 实施与验证

按 [任务清单](tasks.md) 实施，按 [测试计划](test-plan.md) 验证。
提交 review 时写清具体命令/操作与预期，不能只有“跑测试”。

列出当前未决问题、影响和待确认的取舍。改变目标、范围、行为、接口、验收或关键方案时，先暂停受影响的实施，请用户确认当前方案。

## 4. 最终结果

实施后回填最终行为和分支/基线。按[完成标准](../../docs/guidance/spec-driven-development.md#完成标准)简述各项结论和依据，共用证据可合写，单列缺口及剩余工作。
按[带图验收报告](../../docs/guidance/acceptance.md#带图验收报告)在结论旁嵌入 `assets/` 中的 AdvantageScope 截图，注明运行编号、时段、预期与实测，随本文件提交。
结合实际 diff 和[调用处](../../docs/guidance/software-design.md#按最终改动复核)简述职责、命名、可读性与文档影响。有结构变化时核对预计位置和实际落点，举一个不受影响的相邻位置。改长期规则时附正反任务走读结果。
未执行写“未执行”。保留影响结论的失败与复测证据，已失效的结论标为待复测。
```

## 2. tasks.md

```markdown
# 实施任务

- [ ] FR-001：按已批准方案修改对应文件，写代码时[从调用处自查](../../docs/guidance/development.md#从方案到实现)。
- [ ] FR-001：完成 test-plan 的验证并记录结果。
- [ ] 对照方案做[合入前复核](../../docs/guidance/git-workflow.md#合入前复核)，清理多余文件并复测，按[完成标准](../../docs/guidance/spec-driven-development.md#完成标准)写回 `spec.md`。
- [ ] 核对 AdvantageScope 截图会一并入库，交用户 review。
```

## 3. test-plan.md

```markdown
# 测试计划

涉及行为时按[验收操作](../../docs/guidance/acceptance.md)选最小场景和相关反例。
按[完成标准](../../docs/guidance/spec-driven-development.md#完成标准)核对需求和必须保持的行为。在下表写清输入、动作、判据和要保留的证据。交付时单列人工与未覆盖项。

范围：说明受影响能力和必需验证的平台/模式。

| 需求 | 验证命令或操作 | 预期结果与证据 |
| --- | --- | --- |
| FR-001 | 填写当前工作区可执行的命令或具体阅读/操作步骤 | 写可判断的结果及取证位置 |

适用时补充实际阅读路径，长期规则举一个应命中的任务和一个不应扩大范围的反例。
暂不验证：列具体项目和理由。文档改动不必强制跑 Java 测试。
执行结果：实施后填写；未执行前保留“未执行”。
```
