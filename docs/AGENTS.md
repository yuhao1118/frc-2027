# 文档导航与维护

每个开发任务都走 spec 流程：在 `specs/YYYYMMDD-feature/` 下维护本次任务的背景调研、方案和验收记录。`docs/` 只放跨任务复用的指南与约定，不再设 `plans/` 目录。

## 文档怎么组织

| 目录 | 放什么 | 读者 |
| --- | --- | --- |
| 根 `AGENTS.md` / `ARCHITECTURE.md` / `README.md` | 工程规则、架构、怎么跑 | 所有人先读 |
| `docs/guidance/` | 怎么做事：代码风格、开发入门、分支、标定、调参 | 动手前查 |
| `docs/reference/` | 约定：坐标/时间/配置、日志契约、模块模板 | 核对约定时查 |
| `specs/YYYYMMDD-feature/` | 单个开发任务的研究、方案与验收记录 | 回溯某次改动 |

## 维护规则

- 代码、命令、日志键或默认参数变化时，同步更新对应文档。
- 状态只按实际证据填写；图表从原始日志/CSV 生成并保存来源校验和。
- 文档用本地 Markdown，本项目不要求发布飞书。
- `tools/check_documentation.py` 检查活跃文档的死链；改文件名或移动文件时同步更新引用。

## spec 里放什么

新任务的 `specs/YYYYMMDD-feature/`：spec 保存范围与验收，plan 解释实施顺序，research 保存一手依据，tasks 按完成状态更新，test-plan 与 report 保存运行命令、范围、失败次数和未验证项。
