# 文档导航与维护

新增或撤销约束、调整工具或工作流、更新与代码相关的说明时，从这里开始。范围包括根文档、模块规则、Skill 和模板。审批深度按[spec 驱动开发](guidance/spec-driven-development.md)判断。

## 先判断反馈需要改变什么

先弄清**谁在做什么时遇到了什么困难，怎样才算解决**。换一个同类任务，看看哪些判断仍然成立，哪些细节只适用于原例。保留用户明确指定的范围和条件。

个人偏好落实在与该用户的协作中，局部问题直接修正。若同类任务也会遇到困难，先查已有约定。规则已清楚就纠正执行，从正常入口找不到就补入口。确实缺少判断依据时，再把可复用的原则和适用边界写到对应位置。具体例子可以帮助理解，不必逐条变成规定。

## 确定哪一处负责维护

按适用范围区分全局、某类任务、某模块或特定平台。用任务用语、原有术语、符号和路径找已有规定，检索时包含隐藏的 `.agents/skills/`。先查现行入口，再回看历史原因。

| 下次要回答的问题 | 维护位置 |
| --- | --- |
| 怎么快速跑起来，去哪里找代码 | [README](../README.md) 提供短路径 |
| 全工程必须遵守什么，碰到哪类任务先读什么 | [根 AGENTS](../AGENTS.md) 保留全局约束、权限和分发入口 |
| 谁依赖谁，哪个阶段读写，线程怎么分工 | [ARCHITECTURE](../ARCHITECTURE.md) 讲系统关系，实际实现回查生产代码 |
| 某模块怎么扩展和验收 | 最近的模块 `AGENTS.md`。多个子系统共有的规则放[子系统共用规则](../src/main/java/frc/robot/subsystems/AGENTS.md)，局部只补差异 |
| 人如何执行任务或做设计判断 | `guidance/` 按任务组织步骤与判断依据 |
| 精确的约定、字段或可复制的结构是什么 | `reference/` 记录契约、场景和模板。版本、参数已有标准配置时指向配置 |
| Agent 何时调用工具，缺项怎么办，交付什么证据 | [既有 Skill](../AGENTS.md#7-agent-工作流与-skill) 负责执行顺序和交接，引用相应清单与指南 |
| 为什么当时这么选，哪台机器验证过 | [当前任务记录](../specs/AGENTS.md)或 Fast 交付说明。个人路径、临时办法和单次要求留在该次记录 |

## 怎样修改和验收

1. **选定维护位置。** 同一项事实或规定只在一处完整维护。其他入口可保留安全提示、短摘要和链接。遇到矛盾，区分用户要求、当前实现和历史结果。先核对生产调用点、配置和现行规则。实现偏离约定时明确记录差异，不能靠改文档默许越界。
2. **优先补已有章节。** 新主题有独立读者、触发任务或维护周期，合入现有页面会打断阅读时，再拆出文件并说明理由。新增工具通常只扩充清单和安装步骤。仅当有独立的操作流程，才考虑新增 Skill。新目录要能解释里面哪些资料一起维护。
3. **接通实际入口。** 从下一次会说的任务倒推到正文。局部限制放到相关模块的必读路径，跨模块的任务在根导航分发。新指南或参考页在下方目录登记。要求 Agent 一定执行的动作还要进入对应 Skill 或会被复制的模板及完成条件。索引里能搜到不代表任务会经过它。
4. **同步并清理。** 改行为、命令、日志键或默认参数时，查对应说明、示例、布局和验收场景。移动、合并、废弃时用旧名、旧路径、标题锚点和规则原文反查入口、反向链接及重复版本。先迁移仍有效的内容，再删除过期要求。保留已完成 spec 的历史事实。
5. **从头走读。** 不借助本次对话、个人记忆或预先知道的文件名，从用户或 Agent 的正常入口验证一条应命中的任务，再选一条相近但不适用的任务。全局要求用边界场景检查不会附带无关操作。检查链接、步骤、缺项处理和完成条件。撤销约束时确认原任务不再执行旧要求。若只能靠全文搜索发现规则，补上缺失的入口再测。

交付长期变更时，在既有结果里写清“任务 → 入口 → 维护位置 → 实际应做的事”及反例结果。区分静态走读、新会话实测和真实运行。普通勘误只检查受影响处和原入口。文档使用本地 Markdown，状态和图表注明实际证据或数据来源，不引入自建哈希校验。

### 例子：完整工作站增加观测工具

“帮我搭好新电脑”从 [frc-setup](../.agents/skills/frc-setup/SKILL.md) 进入[工作站工具清单](guidance/environment.md#41-完整工作站)，再按[搭建步骤](guidance/workspace-setup.md)逐项安装和核验。观测流程有变化才同步 [frc-observe](../.agents/skills/frc-observe/SKILL.md)。如果只要求编译，停在编译必需项。若只在本次排查临时使用某工具，不把它写成全队前置条件。

## guidance 目录

| 文档 | 内容 |
| --- | --- |
| [spec-driven-development.md](guidance/spec-driven-development.md) | Full / Lite / Fast path 分类、反馈后更新原文和重新评审的条件 |
| [software-design.md](guidance/software-design.md) | 从需求和实际调用判断职责、复用范围与新增结构是否必要 |
| [code-style.md](guidance/code-style.md) | 代码可读性规则与 Spotless 格式化 |
| [acceptance.md](guidance/acceptance.md) | 选验收方式、无人值守运行、三种人工操作、失败定位、[报告截图](guidance/acceptance.md#带图验收报告)与跨年迁移 |
| [development.md](guidance/development.md) | 从方案到实现、按反馈查同类问题、测试分级与回放 |
| [git-workflow.md](guidance/git-workflow.md) | 分支命名、提交信息、PR 标题与正文、版本管理范围 |
| [environment.md](guidance/environment.md) | 环境与依赖：JDK、GradleRIO、vendor 版本、平台支持 |
| [workspace-setup.md](guidance/workspace-setup.md) | 新电脑首次 clone 的工作区搭建步骤 |
| [research.md](guidance/research.md) | 技术调研方法与参考仓库 |
| [localization-walkthrough.md](guidance/localization-walkthrough.md) | 从一次采样、视觉融合走到位姿查询的代码导读 |
| [calibration.md](guidance/calibration.md) | 实车标定流程 |
| [drive-validation.md](guidance/drive-validation.md) | 底盘分轴响应、独立外测、复验与交接卡 |
| [tuning.md](guidance/tuning.md) | 调参与故障定位 |
| [ctre-motor-best-practices.md](guidance/ctre-motor-best-practices.md) | CTRE 电机编程标准：选型/配置/CAN 采样/控制请求/工程接入（条件式必读，见 [子系统 AGENTS](../src/main/java/frc/robot/subsystems/AGENTS.md) 设备文档节） |
| [ctre-integration.md](guidance/ctre-integration.md) | CTRE 底盘接入：测量→生成→路线→验证/维护，参数归属与标定值恢复（底盘生成/装配/标定/物理模型任务必读，见 [子系统 AGENTS](../src/main/java/frc/robot/subsystems/AGENTS.md) 设备文档节） |

## reference 目录

| 文档 | 内容 |
| --- | --- |
| [coordinates-config.md](reference/coordinates-config.md) | 坐标、时间与配置约定 |
| [logging.md](reference/logging.md) | 日志契约与诊断：字段含义、NT/源日志/回放路径对应、排障映射 |
| [verification-scenarios.md](reference/verification-scenarios.md) | Sim IO 能力、自动与遥控场景的输入、判据和额外边界 |
| [module-template.md](reference/module-template.md) | 新机构接入模板，含基础命令的写法、带时间的判断示例和有限行程机构可选的复位 |
| [superstructure-template.md](reference/superstructure-template.md) | 上层流程模板：根图和流程文件怎么写、机构向流程提供什么、代码模板（`templates/`） |
| [commands-v3-architecture.md](reference/commands-v3-architecture.md) | Commands v3 架构：Mechanism 基础动作、唯一上层 StateMachine、OpMode 生命周期；新增机构或设计上层流程时必读 |
| [spec-full-template.md](reference/spec-full-template.md) | Full spec 模板 |
| [spec-lite-template.md](reference/spec-lite-template.md) | Lite spec 模板 |

## 新会话核对

根 `CLAUDE.md` 只写 `@AGENTS.md`，通过官方 import 引入同一份规则。Claude Code 2.1.277 起支持有条件直接加载 AGENTS；上层 CLAUDE 文件、设置或版本会影响加载，因此保留显式 import，避免维护两份规则。Windows 也能使用这种普通文本导入，无需符号链接。

Claude Code 新会话用 `/context all` 核对 Memory files 中的导入；再阅读当前任务对应的模块 `AGENTS.md`。脚本使用 `--bare` 时会跳过 CLAUDE 自动加载，调用者必须显式要求读取根规则、工作流与相关模块规则。其他 agent 也要确认自己的规则入口已加载，不能把加载机制当成强制执行保证。**subsystem 任务**：`--bare`/非自动加载会话须 bootstrap 显式 Read 根 AGENTS 短导航，再完整读 [子系统 AGENTS](../src/main/java/frc/robot/subsystems/AGENTS.md) 获取共用开发规则；CTRE 电机任务按设备文档节确定必读文档并完整 Read——电机手册 `<worktree>/docs/guidance/ctre-motor-best-practices.md`、接入指南 `<worktree>/docs/guidance/ctre-integration.md`，可能一份或两份。委派子 Agent 时 prompt 含 worktree 绝对路径+根 AGENTS+子系统 AGENTS+本任务必读文档的准确绝对路径+先读要求。

官方依据：[项目规则与 AGENTS 导入](https://code.claude.com/docs/en/memory#share-one-file-with-other-coding-tools) · [CLI 的 bare 模式](https://code.claude.com/docs/en/cli-reference#cli-flags)。
