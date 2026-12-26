# 测试计划

r2 已批准。各阶段的运行证据与实测结果另见验收报告。无整车测试可先基于 07e1f9b 准备，整车验收前核对 #27 最终 head 与 CI。

## 第一阶段准备和记录

T1–T7 验证 API、固定三轮、失败回退、原保护和回放。第一阶段报告有通过证据后才能开始 T8。T9 的说明走读随对应阶段进行，实车单独授权。

- 从[工作区搭建](../../docs/guidance/workspace-setup.md)确认 WPILib JDK 25、原生 MuJoCo、项目外 Python 3.12 venv 和 [RobotPy 版本](../../scripts/requirements-agent.txt)。`AGENT_VENV` 指向实际环境。清除 `AKIT_LOG_PATH` 和 `HALSIM_EXTENSIONS`，确认 5810 空闲。只使用本任务进程、回环地址和实际产生的日志。
- 先记录 #27 的完整 head SHA 和评审、CI 结论。资源释放后在该 head 跑对照，避免与其他任务争用整车仿真。按[验收操作](../../docs/guidance/acceptance.md)保留源版本、工作区差异、操作系统、车型、标定版本、场地、起点、种子、供电和轮胎条件。常规场景单独运行。每组热调须有同一 PID、同一 boot 和同一源文件，不能拼接多次启动。
- 整车通过须同时有本次 `run.txt`、`session.txt`、`source.wpilog`、JUnit 判定和 Gradle 成功退出。保留 AI 逐轮 JSON 和决策时刻。中断、短日志和首个错误同样留存，不能用重跑覆盖。

```sh
git status -sb
./gradlew --version
unset AKIT_LOG_PATH HALSIM_EXTENSIONS
lsof -nP -iTCP:5810 -sTCP:LISTEN
./gradlew simScenarios
```

## T1 普通测试与请求边界 · FR-001 至 FR-004

```sh
./gradlew :test --tests '*CourseTuningTest' --tests '*AutoFactoryTest' --tests '*PracticeRoutesTest'
./gradlew build
```

`src/test` 只测生产行为。用可控时钟、原生测试后端和既有命令测试装配核对下表。`src/simtest` 的场景另跑。不为整车判读器另建单测。

重复报文分别覆盖 revision 变化和不变两种情况。两者都不能续期或改变试次。将不同序号在一次注册表更新前连续发出，允许跳号，不补造中间事件。

| 输入与动作 | 观察与判据 |
| --- | --- |
| 默认、±1、±2，同值新轮，0 档恢复 | 以源默认值计算。默认 5 时对应 5、5.125 或 4.875、5.25 或 4.75。另一轴和其余限制逐字段不变。新窗口和 run 独立。 |
| 空串、漏项、多项、超长、错误编码或版本、非有限值、小数、溢出、±3、错轴、错路线 | 无有效候选，无未捕获异常或静默钳位。超长原文不进入日志。检查具体拒绝原因。 |
| 注册失败、注册前残留、旧 boot、旧窗口、相同或倒序 seq、同窗口抢写、错误 ack | 不恢复历史申请，旧包不影响新窗口，重复不续期。同窗冲突撤销，未完成往返确认的首包不能启动。 |
| 10 s 未领取、续发间隔达到 1.5 s、总时长达到 30 s，分别测边界前、恰好到期和迟到续发 | 先查原到期时间。到期及之后都须新窗口，迟到的包不能复活旧值。 |
| 启动拍才到首包、最后一拍冲突、尾包、启动前同轮已确认、执行中再改 | 依次拒绝、拒绝、不能续期、只取一次、保持快照且不留给下一轮。未创建跟随器时 Applied 必为假。 |
| COMBAT_B、未知队号回落 A、FMS、急停、DS 未连接、红方或未知、短场、非练习布局、启动前移动或定位异常 | 不发有效资格或撤销原资格。检验原生模式 ID、实际队号和源模式。普通入口仍由原逻辑决定。 |

## T2 菜单、空申请与隔离 · FR-001、FR-004

```sh
./gradlew simAcceptance -Pscenario=pathfind-menu
./gradlew simAcceptance -Pscenario=pathfind-menu -PsimWorld=2025
./gradlew simAcceptance -Pscenario=pathfind-menu -Pcourse=pathfind-short
./gradlew simAcceptance -Pscenario=course-tuning-reject -Pcourse=sprint
```

从 `opmode/utility/TuningOpModes.java` 检查三项仅有 `@Utility`，再沿调用回到 `AutoFactory` 确认固定轨迹只装配一次。完整练习场仅增加三项 Tuning Utility，Auto 集合不变，ID 唯一。断连恢复旧 Auto ID 不得误进 Utility。历史场地和短场没有调参选项。检查构建产物只含本布局允许的轨迹，不能因调参重新装入开放档或历史 Auto。

在没有写端时启动专用入口，核对预览与拒绝原因。应无位姿重置、无活动试值，`Drive/Request` 保持 Idle，车身无轨迹运动。退出仍能正常选择普通路线。T5 另测禁用时已接纳后切回普通项目，核对旧窗口立即失效。普通路线的实际参数与结果在 T1、T7 对照。

## T3 官方 NT4 回环与 AI 工具 · FR-002、FR-006

获准后先在独立进程用官方 Java Tunable 和 RobotPy 客户端复核 [v1 报文](plan.md)，再对本次 MuJoCo 实例重复。不得连接真实机器人。`status` 只读，`offer` 单轮，`session` 负责多轮。示例的 `SOURCE` 取当前 Gradle 输出的绝对路径。单轮操作和多轮会话分开验证，禁止两个正常写端同时运行。

```sh
"$AGENT_VENV/bin/python" scripts/tune_course.py status --sim --source "$SOURCE"
"$AGENT_VENV/bin/python" scripts/tune_course.py offer --sim --source "$SOURCE" --course sprint --axis kpXy --step 0
```

1. 同步订阅 `/tune`、`/value` 和机器人整体回执，保留首包、确认、续发和采用的时间线。验证回显成功而业务拒绝的实例。高频写入被 NT 合并时按真实输入判读。
2. 在首包、接纳后启动前、运行中分别停写端。另留只读客户端在线。核对窗口失效、不得提示启动、已运行时参数不跳变和重连后重新核对。启动前断连试验由专用模拟步骤保持禁用，待过期后再试启动。
3. 提供其他运行的日志路径、错 boot、旧回执、重复试次、缺授权字段、失效预算和错误环境。工具不得继续发包。实车参数检查只做离线拒绝测试，不向实车探测。检查 JSON 返回状态、原因和进程退出码，不能把“结果未知”报成成功。

## T4 同一 MuJoCo 进程切换和恢复 · FR-003、FR-006、FR-007

AI 先启动第一条命令，读取本次 Gradle 打印的源路径，再在第二个终端运行配对命令。每组只启动一个 Gradle 进程。`--sim` 固定回环 NT4，无需手动操作模拟驾驶站。标准档省略 `-Ppace`，避免进入历史 Auto。

```sh
./gradlew simAcceptance -Pscenario=course-tuning -Pcourse=sprint
```

```sh
"$AGENT_VENV/bin/python" scripts/tune_course.py session --sim --source "$SOURCE" \
  --course sprint --axis kpXy --steps 0,1,0
```

再将两处 `sprint` 同改为 `slalom`，轴改为 `kpHeading`。双八字用 `double-eight` 与 `kpXy`，同样固定 0、1、0 检查传输与恢复。第一阶段最大偏移 ±5% 仅为软件烟测边界，保持相同参数顺序，不按误差临时换档。

| 时段 | 每轮核对 |
| --- | --- |
| 启动前 | 正确 Utility、源路线、预览和新窗口，禁用末段真值和朝向在起点范围内。连续静止、定位健康、供电可比。不得移动模型或用 `resetPose` 掩盖偏差。 |
| 首拍 | 当前 trial 接纳后才启动。记录新 run、调度、根图、跟随器实际两项增益及原限制。按当前默认值，三轮仅选定轴为 5 → 5.125 → 5，另一轴始终 5。 |
| 途中 | 每拍同一快照。交叉检查时相、参考点、估计、真值、过门和供电。另做一次仅限 SIM 的干扰测试。正常写端停止续发后，在 B 运行中用回环客户端提交另一合法档，要求被忽略并能从输入记录找到。 |
| 退出 | 所有门通过、SUCCESS、无接触。沿用 `CourseChecks` 停稳判据。FINISH 后观察至少 0.50 s，底盘 Idle，再禁用。禁用时根图退出，无残留候选。 |
| 整组 | 恰好三段。物理真值、设备和电池跨段连续。A2 需实际使用默认值，允许 A1 和 A2 误差不同。不得从一次对照直接宣称优化。 |

## T5 取消、断连和保护 · FR-002 至 FR-004

| 场景或操作 | 判据和证据 |
| --- | --- |
| `./gradlew simAcceptance -Pscenario=course-tuning-cancel -Pcourse=sprint`，配合 T3 的单轮申请。开始运动后在指定进度禁用，再选普通遥控并保持手柄回中 | 记录一次取消、最终原因、根图交还、Drive 停车和本轮失效。下一模式无残留试值。 |
| `./gradlew simAcceptance -Pscenario=course-tuning-expire -Pcourse=sprint`，配合 T3 接纳后停止续发，模拟驾驶站保持禁用至过期再启动 | 即使另有只读连接也不能采用。无跟随速度，无旧值在下一禁用段复活。 |
| 在 `course-tuning-expire` 的禁用准备段先申请，切回普通项目后再选试调。再次申请后断开 DS，重连后第三次申请才测停发过期。每次用新窗口和独立 `offer`。另在 `course-tuning-cancel` 已启动时断开 AI | 通过模拟驾驶站和 NT 操作，记录窗口、DS、运行快照、退出事件及下一窗口。AI 断开与 DS 断开分开判读。 |
| 运行时 FMS 接入、定位失效、路径缺失、过门超时 | 在命令和框架测试中逐项触发，核对原保护、停止和失败不计分。用 T7 原受阻整车场景复核过门失败与交还。没有整车覆盖的故障明确限于普通测试。 |

## T6 回放与旧日志 · FR-005、FR-008

停止本次 SIM 和试值客户端，清除模拟扩展。对 T4 正常组、T5 失败组和同基线的旧日志分别运行。命令不带场景、部署或写入参数。

```sh
AKIT_LOG_PATH="$SOURCE" ./gradlew run
"$AGENT_VENV/bin/python" -I scripts/wpilog_query.py replay-compare "${SOURCE%.wpilog}_replayed.wpilog"
```

- 先查源身份、原始请求、DS 与时钟。再在同一回放文件内对比 `RealOutputs` 和 `ReplayOutputs` 中的窗口、接受/拒绝、run、实际参数、结果、调度事件和底盘请求。标识、枚举、次序和离散值需相同。浮点项按现有比较工具容差，单列首个分歧与未配对项。不得用源输出驱动判断。
- 旧日志不含此协议时沿原普通路径重算。新日志缺输入或未知版本的分支在生产输入读取测试中覆盖，不伪造整车日志。不生成新试值、不连写端、不创建物理世界。回放不用于宣称换值后的运动收益。

## T7 普通行为回归 · FR-001、FR-004、FR-007

稳定基线和最终内容各跑一次适用场景。在已知相同的输入下对照启动、参考、限制、过门、拒绝、接管和停车。记录不一致处，不能要求两次物理运动逐帧相等。

```sh
./gradlew simAcceptance -Pscenario=course-auto -Pcourse=sprint
./gradlew simAcceptance -Pscenario=course-auto -Pcourse=slalom
./gradlew simAcceptance -Pscenario=course-auto -Pcourse=double-eight
./gradlew simAcceptance -Pscenario=course-auto -Pcourse=slalom -Ppace=open
./gradlew simAcceptance -Pscenario=course-select -Pcourse=double-eight
./gradlew simAcceptance -Pscenario=course-cancel -Pcourse=double-eight
./gradlew simAcceptance -Pscenario=course-blocked -Pcourse=sprint
./gradlew simAcceptance -Pscenario=course-unreviewed -PsimWorld=2025
./gradlew simAcceptance -Pscenario=restart
./gradlew simAcceptance -Pscenario=example
./gradlew simAcceptance -Pscenario=teleop
./gradlew simAcceptance -Pscenario=pathfind-auto -Pcourse=pathfind-short
./gradlew simAcceptance -Pscenario=pathfind-teleop -Pcourse=pathfind-short
```

普通模式即使收到残留请求也不能产生 `APPLIED`。历史 Auto、多段和动态导航保持原参数与原调度。若稳定基线的[模块规则](../../src/main/java/frc/robot/pathplanning/AGENTS.md)要求额外路线，按[场景表](../../docs/reference/verification-scenarios.md)补齐对应初态与四场双入口。无物理、厂商或生成输入变更，模型重导出与硬件配置写入不适用。

## 第一阶段完成条件

回看 T1–T7 的结果，确认两轴各自的固定三轮在同一进程内完成，失败停车、同日志回放、普通菜单和原路线均有可查证据。在 `report.md` 单列第一阶段，附当前版本、场景、实际两项增益、拒绝原因、A2 恢复和回放截图。缺项先补，失败先修复复测。无须证明候选改善。

## T8 第二阶段的五轮决策与独立复验 · FR-007、FR-008

第一阶段通过后再实现和运行本节。先用重复基线、误差响应和限幅记录评估档距。±5% 仅为第一阶段的软件烟测范围。若区分度不足，按[选档方案](plan.md)提出仅限 SIM 的新范围和回退条件，变更协议时先复核并重验边界。不得在实验途中放宽门槛或直接移用到实车。

从新初态另开五轮折返，禁止借用 T4 的前三轮。两条命令按 T4 相同方式配对。以下示例沿用 v1 两方向各一档，最后一轮保留给回退。

```sh
./gradlew simAcceptance -Pscenario=course-search -Pcourse=sprint
```

```sh
"$AGENT_VENV/bin/python" scripts/tune_course.py session --sim --source "$SOURCE" \
  --course sprint --axis kpXy --allowed-steps=-1,0,1 --rounds 5
"$AGENT_VENV/bin/python" scripts/tune_course.py score --source "$SOURCE"
```

1. 从 A1、B1、A2 的完整源记录分别重算平移和航向 P95、峰值、时长与门槛。要求第四轮申请前已有带时刻的比较结果。达到门槛时复跑同档，未达到且条件有效时走另一档。实际 `APPLIED` 必须与当时决策一致，A3 采用默认。禁止写死第四轮或事后补理由。
2. 用手算核对 CLI 的决策字段。若两次 A 的平移 P95 为 0.100、0.110 m，门槛 0.010 m。B 为 0.098 m 时改善 0.007 m，保留原值。B 为 0.090 m 时改善 0.015 m，其他指标合格才可复验。该例只解释算法，不属于实测。
3. 对真实源日志重跑离线评分，结果应与当时完整区间一致。检查刚写入的半帧、缺终态、错误运行、供电不可比、计时无效、试次或时间耗尽，确认不继续发包。对异常使用真实中断记录，不用改写日志造成功样本。
4. 双八字与另一次独立穿桩按[复验规则](plan.md)执行。分别列出期间的 `DroppedSeconds`、`Overflow`、物理与电池 `RunValid`、设备缺测、接触和退出。运动失败与样本无效分开报告。保留默认、候选待复验与推荐差异分别交付。
5. 用 [AdvantageScope](../../dashboards/advantagescope/README.md) 打开本次源日志。报告中嵌入同一 boot 三轮采用值与 DS 区间、B 轮参考和真值及航向、异常停止和回退的截图。每张标出运行、时段和对应判据。另附五轮决策表，与第一阶段证据分组，原始证据可复算。

## T9 现场与说明走读 · FR-004、FR-008

**实车为独立授权项。** 先交出桌面实测和剩余风险。实车授权须覆盖具体车辆、部署、现场动作、候选范围和证据访问。确认安全负责人、人工禁用、停止条件和场地后，先验证禁用状态的申请与过期，再由人逐轮确认。完整 A→B→A 核对同一运行身份、程序未重启、无人改源码或重复部署、真实采用值、实际停车和独立位置记录。遇到可疑运动先禁用，停稳后取证。未授权时不连车，报告明确实车未验证。

- 应命中。队员请求对练习折返多轮试调，`frc-calibrate` 进入先诊断、后仿真、再单独确认实车范围的流程。查“这次到底用了什么”能从入口追到实际构造点。
- 不应命中。只问普通日志、刚换轮或定位不稳时，进入只读观测、标定或排障。无写端、无候选申请、无启动提示。推演未来电梯标定，轨迹模块与机器人统一接线不承担电梯目标决策。
- 交付按平台分列普通测试、MuJoCo、REPLAY、实车和未覆盖项。记录与设计不一致的行为和处理依据，不把已安装软件或旧的回环试验当成通过。

## 合入前整理常驻回归

2026-12-26 用户授权在本分支直接精简重复测试、复测并推原草稿。只对照与 #27 的共同基线 `07e1f9b`。不改生产代码、协议和评分标准。

- `CourseTuningTest` 分别保留启动拍收到正确尾包、无新包且缓存为旧窗口两条路径。核对旧启动身份和窗口的合法、损坏报文都不能改变已接纳回执。保留完整五档、非法输入、边沿冲突、时限、准入、回放及 `AutoFactoryTest` 的实际驾驶站状态和停车。
- `TuningChecks` 只在首次采用时核对整份参数，运行各拍继续核对冻结值、独立输出与试次。沿用 `CourseChecks` 已找到的结束帧核对交还。菜单与五类会话按需跑。临时独立复验、手算和回环探针只保留在原报告。
- 本机相同环境串行运行 `./gradlew --offline --max-workers=2 --console=plain :test --rerun`，记录数量、耗时、完整构建与按需整车。另在临时副本核对与最新版 #27 的合并结果，不把 #27 后续提交带入本分支。
