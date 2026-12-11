# 调研记录

调研三支强队 2025 和 2026 的上层流程是怎么分文件的，再看本工程的现状。本地路径在 `/Users/yuhao1118/frc-workspace/research/repos/`。

## 1. 强队的组织方式

| 队伍与版本 | 文件与行数 | 证据 | 采纳结论 |
| --- | --- | --- | --- |
| 254，2025，`ae1aa58` | `superstructure/` 共 6 个文件：`SuperstructureState` 299 行、`StateTransition` 58 行、`SuperstructureStateMachine` 574 行、`ModalSuperstructureTriggers` 1222 行、`CoralStateTracker` 131 行、`AStarSolver` 82 行 | 状态是一个枚举，每个枚举值直接写出电梯高度和手腕角度；通用的状态机运行器和每季重写的触发逻辑是两个文件 | 采纳：状态表用“一个枚举值写出机构目标”的写法；通用部分和每季重写的部分分开 |
| 1678，2025，`413a90e` | `superstructure/` 共 3 个文件：`Superstructure` 1078 行、`SuperstructureConstants` 290 行、`MotionPlanner` 352 行 | 一个宿主类、一个常量类、一个运动规划类 | 采纳：数值集中到一个 `SuperstructureConstants` |
| 1678，2026，`0f403dd` | `superstructure/` 共 2 个文件：`Superstructure` 1085 行、`SuperstructureConstants` 201 行 | 同上，少了运动规划类 | 说明新赛题时强队也是整体重写上层流程 |
| 2910，2026，`921c85b` | `subsystems/SuperStructure.java` 685 行 | 用公开的 `WantedState` 接收请求，用私有的 `CurrentState` 表示实际状态，在 `periodic()` 里逐个状态处理 | 不采纳：这是 Commands v2 的写法，本项目用 Commands v3 的根图 |
| 1778，2025，`217cfdb` | `Superstructure.kt` 357 行：状态枚举里每个状态写出五个机构目标；转移是一张列表，每条是“当前状态、下一状态、条件” | 状态和转移集中在两个相邻的位置 | 采纳：业务语义集中表达；本任务的流程来自它 |

三支强队都没有把骨架和赛题做成编译上的隔离，它们靠文件少、角色清楚，每个赛季整体重写上层流程。254 最接近本任务的目标：`SuperstructureStateMachine` 是通用的运行器，`SuperstructureState` 和 `ModalSuperstructureTriggers` 每季重写。

## 2. 本工程的现状

| 事实 | 来源 |
| --- | --- |
| `superstructure/` 有 14 个 Java 文件，共 2926 行 | `wc -l` |
| `Superstructure.java` 974 行，分九个小节，其中“reef 感知”一节 60 行，另外有多处按具体状态名分支的代码 | `Superstructure.java` 第 783 到 841 行、第 654 到 701 行 |
| 宿主类的构造函数接收 10 个参数，其中 4 个只服务于 reef 判断 | `Superstructure.java` 第 121 到 142 行 |
| 一个状态的定义分散在流程文件的登记、转移、完成条件和状态表文件四处 | `CoralGraph.java` 第 22 到 44 行、第 62 到 78 行、第 196 行以后；`SuperstructureState.java` 第 124 行以后 |
| 包外的使用方只有四处：`RobotContainer`、`ControlBindings`、`MaterialSimulation`、`HeldGamePieces` | 对 `src/main/java` 检索 `frc.robot.superstructure` 的引用 |

## 3. 框架规则

现行规则在 [Commands v3 目标架构](../../docs/reference/commands-v3-architecture.md) 第 2 节，本任务沿用其中的四条：

- 上层流程只有一张根图，图变大时按状态或连线拆文件，仍属于同一张图。
- 状态绑定的命令用 Commands v3 的原语组合，不另写一套阶段和转移的封装。本任务的 `host.stage(...)` 只是登记状态的简写，转移仍直接调用 `switchTo` 和 `when`。
- 目标、物料、故障这类上下文可以长期存在，供图读取，但不用它们再驱动一份独立的状态迁移。
- 多个机构的目标联合决定时，由上层流程的状态命令同时占用机构并写入目标。

## 4. 结论与缺口

- r1 曾提出用 `Season` 接口把骨架和赛题在编译上隔开。强队没有这种做法，用户在 review 时选择不设接口，只重排文件。
- r2 曾保留一个负责到位、超时和物料确认的类。用户在 review 时指出这三项是机构内部的概念，r3 把它们移到机构层，依据是机构已经自带一部分这样的判断：电梯有 `Elevator/AtGoal`，手臂用电流判断是否持有物料，intake 用对射传感器判断是否有 Coral。
- 现有的机构代码模板 `Mechanism.java.template` 写于 Commands v3 迁移时，和实际代码有三处不同：仿真 IO 的写法、动作的提供方式、缺少到位和超时等查询。r3 把更新它列入范围。
- 没有调研 Java 队伍之外的做法。
