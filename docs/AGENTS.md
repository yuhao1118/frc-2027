# 文档导航与维护

`docs/` 只放跨任务复用的指南与约定。Full / Lite 任务的研究、方案和验收记录放 `specs/YYYYMMDD-feature/`；Fast path 不建 spec 目录。分类与审批流程见 [spec 驱动开发](guidance/spec-driven-development.md)。

## 文档怎么组织

| 目录 | 放什么 | 读者 |
| --- | --- | --- |
| 根 `AGENTS.md` / `ARCHITECTURE.md` / `README.md` | 工程规则、架构、怎么跑 | 所有人先读 |
| `docs/guidance/` | 怎么做事：spec 流程、代码风格、开发入门、分支、环境、搭建、调研、标定、调参 | 动手前查 |
| `docs/reference/` | 约定：坐标/时间/配置、日志契约、模块模板、spec 模板 | 核对约定时查 |
| `specs/YYYYMMDD-feature/` | 单个开发任务的研究、方案与验收记录 | 回溯某次改动 |

## guidance 目录

| 文档 | 内容 |
| --- | --- |
| [spec-driven-development.md](guidance/spec-driven-development.md) | spec 驱动开发：Full/Lite/Fast path 分类、审批规则、工作流 |
| [code-style.md](guidance/code-style.md) | 代码可读性规则与 Spotless 格式化 |
| [development.md](guidance/development.md) | 开发入门：编译、仿真、改动、回放 |
| [git-workflow.md](guidance/git-workflow.md) | 分支管理与版本控制约定 |
| [environment.md](guidance/environment.md) | 环境与依赖：JDK、GradleRIO、vendor 版本、平台支持 |
| [workspace-setup.md](guidance/workspace-setup.md) | 新电脑首次 clone 的工作区搭建步骤 |
| [research.md](guidance/research.md) | 技术调研方法与参考仓库 |
| [calibration.md](guidance/calibration.md) | 实车标定流程 |
| [tuning.md](guidance/tuning.md) | 调参与故障定位 |
| [ctre-motor-best-practices.md](guidance/ctre-motor-best-practices.md) | CTRE 电机编程标准：选型/配置/CAN 采样/控制请求/工程接入（条件式必读，见 [子系统 AGENTS](../src/main/java/frc/robot/subsystems/AGENTS.md) 设备文档节） |
| [ctre-integration.md](guidance/ctre-integration.md) | CTRE 底盘接入：测量→生成→路线→验证/维护，参数归属与标定值恢复（底盘生成/装配/标定/物理模型任务必读，见 [子系统 AGENTS](../src/main/java/frc/robot/subsystems/AGENTS.md) 设备文档节） |

## reference 目录

| 文档 | 内容 |
| --- | --- |
| [coordinates-config.md](reference/coordinates-config.md) | 坐标、时间与配置约定 |
| [logging.md](reference/logging.md) | 日志契约与诊断：字段含义、NT/源日志/回放路径对应、排障映射 |
| [verification-scenarios.md](reference/verification-scenarios.md) | 仿真验证场景：Sim IO 能力、straight/arc + 禁用停车 + 取消重运行 |
| [module-template.md](reference/module-template.md) | 新机构接入模板，含基础命令的写法、带时间的判断示例和有限行程机构可选的复位 |
| [superstructure-template.md](reference/superstructure-template.md) | 上层流程模板：根图和流程文件怎么写、机构向流程提供什么、代码模板（`templates/`） |
| [commands-v3-architecture.md](reference/commands-v3-architecture.md) | Commands v3 架构：Mechanism 基础动作、唯一上层 StateMachine、OpMode 生命周期；新增机构或设计上层流程时必读 |
| [spec-full-template.md](reference/spec-full-template.md) | Full spec 模板 |
| [spec-lite-template.md](reference/spec-lite-template.md) | Lite spec 模板 |

## Agent Skill

四份操作流程 Skill 在 `.agents/skills/`，根 [AGENTS.md](../AGENTS.md#7-agent-工作流与-skill) 按任务阶段导航：[frc-setup](../.agents/skills/frc-setup/SKILL.md) · [frc-run](../.agents/skills/frc-run/SKILL.md) · [frc-observe](../.agents/skills/frc-observe/SKILL.md) · [frc-debug](../.agents/skills/frc-debug/SKILL.md)。Skill 引用本目录的权威来源，不复制版本或审批规定。

## 维护规则

- 代码、命令、日志键或默认参数变化时，同步更新对应文档。
- 状态只按实际证据填写；图表注明原始日志或数据出处，不引入自建哈希校验。
- 文档用本地 Markdown，本项目不要求发布飞书。
- 改文件名或移动文件时同步更新引用，交付前审读相关文档。

## 新会话核对

根 `CLAUDE.md` 只写 `@AGENTS.md`，通过官方 import 引入同一份规则。Claude Code 2.1.277 起支持有条件直接加载 AGENTS；上层 CLAUDE 文件、设置或版本会影响加载，因此保留显式 import，避免维护两份规则。Windows 也能使用这种普通文本导入，无需符号链接。

Claude Code 新会话用 `/context all` 核对 Memory files 中的导入；再阅读当前任务对应的模块 `AGENTS.md`。脚本使用 `--bare` 时会跳过 CLAUDE 自动加载，调用者必须显式要求读取根规则、工作流与相关模块规则。其他 agent 也要确认自己的规则入口已加载，不能把加载机制当成强制执行保证。**subsystem 任务**：`--bare`/非自动加载会话须 bootstrap 显式 Read 根 AGENTS 短导航，再完整读 [子系统 AGENTS](../src/main/java/frc/robot/subsystems/AGENTS.md) 获取共用开发规则；CTRE 电机任务按设备文档节确定必读文档并完整 Read——电机手册 `<worktree>/docs/guidance/ctre-motor-best-practices.md`、接入指南 `<worktree>/docs/guidance/ctre-integration.md`，可能一份或两份。委派子 Agent 时 prompt 含 worktree 绝对路径+根 AGENTS+子系统 AGENTS+本任务必读文档的准确绝对路径+先读要求。

官方依据：[项目规则与 AGENTS 导入](https://code.claude.com/docs/en/memory#share-one-file-with-other-coding-tools) · [CLI 的 bare 模式](https://code.claude.com/docs/en/cli-reference#cli-flags)。
