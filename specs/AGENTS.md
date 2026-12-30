# specs 目录维护

Full / Lite 新建目录前[先找当前任务](../docs/guidance/spec-driven-development.md#先找当前任务)。同一交付沿用最初的 `specs/YYYYMMDD-feature/`。Fast path 不单独建目录。

## 目录约定

```text
specs/
├── AGENTS.md                                # 本文件
├── YYYYMMDD-feature-name/                   # 一个任务一个目录
│   ├── spec.md                              # 需求、范围、验收标准
│   ├── plan.md                              # 技术设计（Full 必需，Lite 不建）
│   ├── research.md                          # 调研依据（Full 必需，Lite 写在 spec.md）
│   ├── tasks.md                             # 有序实施清单
│   ├── test-plan.md                         # 整体用例、判据和预计总用时
│   ├── report.md                            # Full 验收报告（Lite 在 spec.md 回填）
│   └── assets/                              # 带图报告才需要的 AdvantageScope 截图
```

## 选择 spec 深度

按[分类、设计与验收深度](../docs/guidance/spec-driven-development.md)选择 [Full 模板](../docs/reference/spec-full-template.md) 或 [Lite 模板](../docs/reference/spec-lite-template.md)。设计取舍和实际结构复核写在模板已有章节，不另建文件。

## 维护规则

- 人或 AI 给出反馈后，按[修订规则](../docs/guidance/spec-driven-development.md#4-修正与再评审)直接改相关正文和清单。只留当前方案、有效决策和未决问题。不要给草稿编号、追加旧方案或按轮次另存文件。历史查 Git 或会话，已结束的任务保留原样。
- `spec.md` 写明当前状态和实际获准的范围。关键变化先暂停受影响的实施，等用户确认当前方案。
- 先按[验收预算](../docs/guidance/spec-driven-development.md#验收预算)合并用例。Lite 的最终行为、实测总用时和未验证项写回 `spec.md`，Full 写入 `report.md`。改判据时[保留原结果和调整依据](../docs/guidance/spec-driven-development.md#验收标准与需求不符时)。过程排查留在会话。
- 区分普通测试、SIM、REPLAY 和实车。未跑平台不填通过。需要图形证据时按[带图验收报告](../docs/guidance/acceptance.md#带图验收报告)交付。
- 长期要求按[文档维护规则](../docs/AGENTS.md)回到对应任务入口，不能只留在 spec。
