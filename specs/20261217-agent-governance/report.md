# Agent 规则维护与软件设计评审 · 验收报告

2026-12-17 · [r1 已批准](spec.md) · `codex/agent-governance` · 基线 `80fee95`。本次交付仅含 Markdown。以下为提交前的验收记录。

## 任务入口走读

下表从正常入口静态走读，未另启 Agent 会话。具体安装与工具探测的覆盖见下一节。

| 场景 | 实际路径和判定 |
| --- | --- |
| FR1 增加长期规则 | [根第 1 节](../../AGENTS.md#1-动手前先确定归属) → [文档维护](../../docs/AGENTS.md) → 选最窄适用范围、主文和执行入口。再加一个工作站 CLI，沿用工具表和安装章节，现有 Skill 遍历表即可，无需重列版本或新建 Skill。 |
| FR1 临时使用或撤销 | “仅这次临时用工具”只进本次结果。撤销工具要求时反查清单、安装说明、Skill、验收和旧名，检查完整搭建不再要求已撤销的工具，不追改历史 spec。 |
| FR2 Fast / Lite | 单处勘误只走原入口与相关引用，无额外表格。局部调整对位到点判定从 `ControlBindings` 读到 `DriveToPose`，Lite 在方案里交代已有职责和最小变化，结果里复查命名和调用方，无需提前抽取通用策略。 |
| FR2 Full | 根 → [设计指南](../../docs/guidance/software-design.md) → [Full 模板](../../docs/reference/spec-full-template.md) 的 plan、tasks、test-plan、report。假设单个调用方做射球修正，先考虑局部计算。若有多个模块依赖同拍解，追踪解算方 → `ShotState` → 只读消费者，明确失效处理。只加第二目标时改场地与目标选择，解算输入不变则不改 IO。没有实现射球功能。 |
| FR3 完整搭建 | [README](../../README.md) → [工作区搭建](../../docs/guidance/workspace-setup.md)，或根第 7 节 → [frc-setup](../../.agents/skills/frc-setup/SKILL.md) → [工具清单](../../docs/guidance/environment.md#41-完整工作站)。直接说“setup 这个项目”即走完整搭建。桌面端和 CLI 分别核实，缺 CLI 时用 npm 全局安装，只装桌面端、临时 npx 或自检失败均不能报就绪。 |
| FR3 只编译 / 看仿真 | 编译只读编译必需项，不要求 Node、CLI 或研究仓库。图形观测从 [frc-observe](../../.agents/skills/frc-observe/SKILL.md) 进入[命令行观测](../../dashboards/advantagescope/README.md#命令行观测)，按需回到单项补装。只查数值仍能直接用既有日志工具。 |
| FR4 存量治理 | [架构](../../ARCHITECTURE.md) → [状态清单](../../src/main/java/frc/robot/robotstate/AGENTS.md) → `PowerManager.update`、`PowerState.accept`、`Drive.runVelocity`。核实调度前发布、重置位姿即时发布、健康摘要按变化记录。定位导读与底盘规则已校正筛选、坐标、调用顺序和测试名。Commands v3 按实际初始化绑定、流程文件和根图装配区分职责。 |

## 执行过的检查

- macOS 已有环境运行 `npm view ascope version engines.node` 和 `ascope --version`，均为 0.1.1，包要求 Node ≥22.15.0。`fnm exec --using=22.23.2 npm list --global ascope --depth=0` 确认该环境全局包。默认终端 Node 20.19.4，`ascope doctor --json` 实际使用 v22.23.2，返回 `ok=true`、桌面端路径、`running=false`。指定不存在的应用路径时返回 `ok=false`、`APP_PATH`，符合缺项判据。
- 核对 `ascope app`、`source`、`snapshot` 和 `screenshot` 的 `--help`，用独立会话名查 `app status`，未启动桌面会话。
- 项目外临时使用 `remark-cli`、`remark-gfm` 和 `remark-validate-links`，以 `--no-stdout --frail` 检查现行文档、模块、Skill 和本任务记录的本地路径与标题锚点。另将模板代码块展开为 Full 六份和 Lite 三份文件，使用 `repository:false` 检查临时目录中的相对链接。均通过。未将工具加入项目。
- 用 `diff` 比对两个指南目录中的 Markdown 文件与索引，21 项一致。Ruby YAML 解析四份 Skill 的头部成功。用 `rg` 反查旧术语和实际源码，审读 `git diff`、`git status --short -uall` 与未跟踪的新文件，`git diff --check` 通过。

## 结构复核与边界

根入口由 183 行收拢至 90 行，保留分类、当前版本确认、批准范围、硬件权限、主循环、回放、生成资产、模块必读和验收边界。重复的包树、状态枚举、工作站工具副本和独立的 Skill 列表分别改为任务导航或引用。常设文档只新增设计指南，文件内命名继续由代码风格维护。发现旧的 `RobotStateTest` 指向和按钮绑定归属冲突，已在相关入口一并更正。无批准范围偏差。

仅验证现有 macOS 工具和文档路径。未全新安装、未运行 Windows/Linux、Java 构建、SIM、REPLAY、图形观测或实车，未检查所有外部网址。人工走读不能保证每个客户端自动加载或执行规则。并行的配电改动不在本分支内，两者合并时需按最终代码复核配电时序和状态表。
