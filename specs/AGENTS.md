# specs 目录维护

Full / Lite 任务在 `specs/YYYYMMDD-feature/` 下维护研究、方案和验收记录；Fast path 不建 spec 目录。历史 spec 保留事实，不追改。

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
│   └── report.md                            # 验收记录（完成后填写）
```

## 选择 spec 深度

按[分类、设计与验收深度](../docs/guidance/spec-driven-development.md)选择 [Full 模板](../docs/reference/spec-full-template.md) 或 [Lite 模板](../docs/reference/spec-lite-template.md)。设计取舍和实际结构复核写在模板已有章节，不另建文件。

## 维护规则

- 同一任务只维护一份当前有效 spec；历史已完成 spec 不追改。
- spec 记录 revision、状态和用户确认哪一版；没有实际用户确认不得填写已批准。
- 活跃任务的修正同步更新对应文档；改变目标、范围、行为、验收或关键方案时重新 review。
- Lite 的最终行为、验证结果和未验证项写回 `spec.md`；Full 写入 `report.md` 并完成任务清单。
- 验收报告区分普通测试、仿真和实车；未跑平台不填通过。
- 长期要求按[文档维护规则](../docs/AGENTS.md)回到对应任务入口，不能只留在 spec。
