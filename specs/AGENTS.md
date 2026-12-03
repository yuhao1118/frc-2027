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

参见 [spec 驱动开发](../docs/guidance/spec-driven-development.md)：

- **Full**：大需求、跨模块、新机构、架构、重要控制/定位融合/日志回放契约/物理模型/依赖变更。必需 spec/plan/research/tasks/test-plan，report 验收后填。
- **Lite**：明确局部小需求。必需 spec（含技术方案和调研）/tasks/test-plan。
- **Fast path**：例外，不建 spec 目录。

## 维护规则

- 同一任务只维护一份当前有效 spec；历史已完成 spec 不追改。
- spec 记录 revision、状态和用户确认哪一版；没有实际用户确认不得填写已批准。
- 活跃任务的修正同步更新对应文档；改变目标、范围、行为、验收或关键方案时重新 review。
- Lite 的最终行为、验证结果和未验证项写回 `spec.md`；Full 写入 `report.md` 并完成任务清单。
- 验收报告区分普通测试、仿真和实车；未跑平台不填通过。
- 任务完成后的可复用经验提升到 `docs/guidance/` 或 `docs/reference/`。
