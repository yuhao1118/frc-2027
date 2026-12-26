# specs 目录维护

Full / Lite 新建目录前[先找当前任务](../docs/guidance/spec-driven-development.md#先找当前任务)。同一交付沿用最初的 `specs/YYYYMMDD-feature/`，按[修订规则](../docs/guidance/spec-driven-development.md#4-修正与再评审)核对历次需求去向，更新相关文件。Fast path 不单独建目录。

## 目录约定

```text
specs/
├── AGENTS.md                                # 本文件
├── YYYYMMDD-feature-name/                   # 一个任务一个目录
│   ├── spec.md                              # 需求、范围、验收标准
│   ├── plan.md                              # 技术设计（Full 必需，Lite 不建）
│   ├── research.md                          # 调研依据（Full 必需，Lite 写在 spec.md）
│   ├── tasks.md                             # 有序实施清单
│   ├── test-plan.md                         # 测试范围与命令
│   ├── report.md                            # Full 验收报告（Lite 在 spec.md 回填）
│   └── assets/                              # 随验收报告提交的 AdvantageScope 截图
```

## 选择 spec 深度

按[分类、设计与验收深度](../docs/guidance/spec-driven-development.md)选择 [Full 模板](../docs/reference/spec-full-template.md) 或 [Lite 模板](../docs/reference/spec-lite-template.md)。设计取舍和实际结构复核写在模板已有章节，不另建文件。

## 维护规则

- 续改保留原目录和日期。已有报告时区分前次证据与最新结果，归档任务保留历史事实。
- spec 记录 revision、状态和用户确认哪一版；没有实际用户确认不得填写已批准。
- 活跃任务的修正同步更新对应文档；改变目标、范围、行为、验收或关键方案时重新 review。
- Lite 的最终行为、验证结果和未验证项写回 `spec.md`；Full 写入 `report.md` 并完成任务清单。
- [带图验收报告](../docs/guidance/acceptance.md#带图验收报告)区分普通测试、仿真和实车。未跑平台不填通过。
- 长期要求按[文档维护规则](../docs/AGENTS.md)回到对应任务入口，不能只留在 spec。
