# 验收报告

以下保留历史验收结果摘要。原始日志、临时取证文件及未随报告提交的截图不在 Git 中；本报告不提供这些文件的下载。需要新的证据，请按相应试验方法重新采集。

[PR #4](https://github.com/yuhao1118/frc-2027/pull/4) · `codex/agent-governance` · 基线 `80fee95` · [r2 任务记录](spec.md)。2026-12-17 至 18 日，macOS 27.3 arm64、Temurin 25.0.4.1、WPILib 2027.0.0-alpha-8。

**当前结果**为普通测试 179/179、输入检查 5/5。手柄扩展后的直线、禁用、重跑、驾驶、电梯通过。独立弧线复跑 8 次，4 次超时。自动验收能报告失败，停车稳定性仍待查。以下区分本次最新实现 `f44468f`、此前阶段和未验证项。

## 为什么到了终点还会超时

判定停车要求位置、朝向、线速度和角速度[同时达标至少 100 ms](../../src/main/java/frc/robot/pathplanning/TrajectoryConstants.java)。下面两次仿真都到达了[预期终点](../../src/simtest/java/frc/robot/auto/AutoChecks.java)附近，停车结果不同。[8 次记录](#弧线仍会超时)列出了各次 JUnit 判定。

两张 AdvantageScope 截图使用相同的纵轴刻度，均展示结果出现前 1.16 s 到之后 0.20 s。蓝线是目标朝向，橙线是估计朝向，读左轴。紫线是角速度，读右轴。虚线标出 `Auto/Result` 变化时刻，横轴从各自的源日志起点计秒。

**第 1 次超时 · `arc-f82f0765`**。221833.934 s（图中 +6.36 s）时，位置误差仅 0.0083 m，但朝向偏了 3.27°，超过 1.5° 的容差。线速度 0.112 m/s，高于上限 0.10 m/s。角速度为 −0.174 rad/s，绝对值也超过 0.12 rad/s。四项同时达标最长约 70 ms，程序报 `GATE_TIMEOUT`。

![AdvantageScope 截图，弧线第 1 次停车时估计朝向为 0.943 rad，程序超时](assets/arc-timeout.png)

**第 5 次通过 · `arc-9bbfc66f`**。221896.311 s（图中 +5.19 s）时，位置误差 0.0101 m，朝向误差 0.45°，线速度 0.074 m/s，角速度 0.056 rad/s。四项同时达标约 109 ms，程序报 `SUCCESS`。

![AdvantageScope 截图，弧线第 5 次停车时估计朝向为 0.992 rad，程序成功结束](assets/arc-success.png)

## 规则与目录走读

| 下次任务 | 实际落点和检查结果 |
| --- | --- |
| 继续在本 PR 上改手柄 | [根规则](../../AGENTS.md#0-需求入口与-spec-流程) → [先找当前任务](../../docs/guidance/spec-driven-development.md#先找当前任务) → 本目录。已有报告也继续修订。单纯解释不创建文档，独立机构需求另行分类。保留各次实际确认。 |
| 新增或撤销一项长期规则 | [文档维护](../../docs/AGENTS.md) 先选适用范围和主文，反查 Skill 和模板。临时使用不扩大为全队约束。仅用户点名触发[独立审查](../../docs/guidance/development.md#独立代码审查仅手动触发)。本次未触发。 |
| 改电梯验收高度 | 按目录直接找到 [ElevatorChecks](../../src/simtest/java/frc/robot/elevator/ElevatorChecks.java)，动作与故障退出在同包 ElevatorScenario。驾驶和手柄协议无需修改。增加场景在 [SimScenario](../../src/simtest/java/frc/robot/SimScenario.java) 登记一次。 |
| 移植两支手柄 | [公共状态](https://github.com/yuhao1118/frc-2027/blob/f994f93484612411c4ef3bc5ace1802474fb1492/scripts/sim/common/GamepadState.java)按位置和快照描述输入，年度类负责设备差异。未将本队按键和日志带入通用工具。生产仍只读 0 号口。 |
| 验收机器人行为 | [验收指南](../../docs/guidance/acceptance.md) 指向整车任务。当前 `src/simtest` 仅 [RobotBehaviorTest](../../src/simtest/java/frc/robot/RobotBehaviorTest.java) 是 JUnit 入口，删除 4 个判据测试类及假日志工厂。实际禁用、取消和独立终点检查仍运行。 |

以上为入口走读，未另开 Agent 会话。本 PR 的四组记录整理为原目录的六份 Full 文件。保留历次确认和实测，未重写 Git 历史或改动其他任务的 spec。归并时对比 `origin/main` 检查 32 份新增或修改的 Markdown，417 个本地引用、13 个指向本仓库固定提交的引用和展开模板后的 12 个引用均可定位。4 个 Skill 头部可解析，`git diff --check` 通过。未逐个验证外站。

## 构建和输入

| 项目 | 结果 |
| --- | --- |
| `./gradlew --offline spotlessCheck build simChecks simScenarios` | 通过。普通测试 179/179，输入检查 5/5，列出 6 个场景。改动前 `simChecks` 的 18 项中有 15 项测试验收逻辑，移除后，原 3 项输入检查扩充为 5 项。 |
| 2027 桌面 HAL | 从 XboxController、DualSenseController 和 Gamepad 读回输入。两种同型号组合、混搭、六轴、组合键、八向、回中、独立拔出和重连、换型号与退出通过。开发中修正了从 XboxController 的 `getHID()` 读取设备型号的调用。 |
| 2026.2.1 桌面 HAL | 用 `javac --release 17` 单独编译 common 和 wpilib2026，使用该年 jar 与 JNI 在 JDK 25 运行 `java -ea sim.DriveExample`，混搭、读回、禁用和断开通过。临时读回另验双 Xbox、双 PS5、八向、换型和重连，Xbox 主键和 PS5 麦克风键均按约定被拒绝。 |
| 文档与入口 | 从 [README](../../README.md) 找双手柄示例，其 Java 片段分别按 17 和 25 编译通过。从 [frc-run](../../.agents/skills/frc-run/SKILL.md) 进入[验收指南](../../docs/guidance/acceptance.md#增加场景或换项目)，改电梯动作直接跑 `simAcceptance`，验证 PS5 输入只跑工具读回，均不要求为判据再写单测。入口为静态走读，未另开会话。检查相对链接、Skill 元数据、旧接口残留、diff 和新增文件。 |

[Gradle 接线](../../gradle/simtest.gradle)将工具读回和整车源集分开。`simChecks --dry-run` 不编译 Robot 或场景，`build --dry-run` 不运行整车。`jar tf` 无输入类或整车验收源码。文档归并前再次执行构建，Gradle 复用已通过的测试结果，未计作新一轮整车运行。

## 无窗口整车仿真

按 `./gradlew --offline simAcceptance -Pscenario=名称` 逐次运行。蓝方，起点 `2,2,0`，种子 `6766`，桌面 HAL 输入。每次都有独立 `source.wpilog`、`run.txt`、`session.txt`（完成）、JUnit XML 和 HTML 报告。手柄扩展阶段已核对 34 个目录。下表单元格记录 UUID 前八位、JUnit 判定和日志使能时段（秒）。本轮手柄对照基线用 `git archive e329a99` 解出后独立构建；其历史运行记录中的 Git 状态来自父工作区。

| 场景 | 每周期写手柄 | 最终按步骤写手柄 | 最终结果 |
| --- | --- | --- | --- |
| straight | 5dfb47e5 通过 221348.163–221350.925 | 4cd35aad 通过 221822.522–221825.276 | 成功停车时估计位置误差 0.0072 m |
| disable | 3b317397 通过 221364.111–221364.758 | 1fafa5b7 通过 221838.411–221839.046 | 取消后模型速度从 0.951 降至 0.000 m/s |
| restart | bdcb3172 通过 221368.831–221369.481、221369.962–221374.561 | 4c08f170 通过 221843.176–221843.824、221844.294–221848.064 | 第一次取消停车，第二次弧线在独立终点停稳 |
| teleop | c217fec9 通过 221378.672–221380.842 | afe52879 通过 221861.138–221863.321 | 221862.142 s 接管，重按后重新启动，221862.932 s 断连取消 |
| elevator | d4134cfc 通过 221384.908–221388.204 | 3a68ca2a 通过 221876.374–221879.823 | 冷启动复位，上行至 1.1009 m，再下行至 0.2009 m |

### 电梯两次请求都到位

**`elevator-3a68ca2a`**。蓝线是目标高度，橙线是仿真实测高度。复位后，电梯在 221878.843 s 到达上位，目标 1.1000 m，实测 1.1009 m。随后在 221879.813 s 到达下位，目标 0.2000 m，实测 0.2009 m。两次 `Superstructure/RequestStatus` 都返回 `SUCCESS`。虚线停在下行完成时刻（图中 +5.26 s）。

![AdvantageScope 截图，电梯先上行再下行，光标处显示目标 0.2 米、实测 0.200874 米和请求成功](assets/elevator-height.png)

### 弧线仍会超时

同条件每组 8 次。手柄改动前的 `e329a99` 有 7 次成功，手柄初版 3 次，最终 4 次。手柄初版和基线的后 4 次交替执行。最终版只在步骤切换时写手柄，减少重复调用，未改变每周期一次发包、场景时长或控制参数。结果仍有波动，不能证明此调整改善了超时，也不能排除改动影响发生频率。

| 顺序 | 基线 | 每周期写手柄 | 最终按步骤写手柄 |
| --- | --- | --- | --- |
| 1 | ca075958 通过 221575.097–221578.266 | db76a5a4 超时 221355.037–221359.952 | f82f0765 超时 221829.387–221834.294 |
| 2 | baad727d 通过 221582.531–221587.069 | 3b6160e8 超时 221486.468–221491.365 | 7fcedf05 超时 221852.165–221857.082 |
| 3 | 6a698677 超时 221591.154–221596.053 | 10c2ecf0 超时 221495.559–221500.468 | 24d7e0c8 超时 221867.402–221872.311 |
| 4 | 3565f771 通过 221600.162–221604.683 | 55b5f4d1 通过 221504.527–221508.337 | d201618d 超时 221883.946–221888.866 |
| 5 | daae1d2d 通过 221672.202–221676.744 | 9f1bfad4 通过 221663.456–221668.032 | 9bbfc66f 通过 221892.970–221896.672 |
| 6 | 6bc6277b 通过 221680.823–221684.504 | 31030476 通过 221688.667–221693.226 | 5d0be14d 通过 221900.789–221904.066 |
| 7 | a6e94af3 通过 221706.335–221710.865 | 2198d256 超时 221697.323–221702.244 | b22ae76a 通过 221908.136–221911.313 |
| 8 | 3e0ef49e 通过 221714.997–221719.607 | 34da0f80 超时 221723.741–221728.657 | fd9b910b 通过 221915.394–221919.932 |

用 `wpilog_query.py fields` 和 `values` 取出驾驶输入、路线、估计与模型位姿、轮程速度和请求。24 次独立弧线运行在跟随期间均选中 `arc`，0 号口连接，记录的三个驾驶轴为零，按钮全部松开。到路线终态时 `Auto/TargetPose` 均符合[独立预期](../../src/simtest/java/frc/robot/auto/AutoChecks.java) (4 m, 3 m, 1 rad)，`Drive/Request` 转为 Idle 并保持到禁用。

- 首次超时在 221359.581 s，估计位置误差 0.0115 m，朝向差 2.30°。基线第 3 次在 221595.692 s 同样返回 `GATE_TIMEOUT`，朝向差 2.24°。
- 最终版第 1–4 次同时符合四项停车容差的最长连续时间依次约 70、0、69、69 ms，均不足 100 ms。这 4 次超时运行在禁用前最后一帧的线速度均低于 0.002 m/s。第 5–8 次达标时连续稳定 100–110 ms。
- 通过表示在路线成功时满足现有判据。最终版第 7、8 次在后续观察结束时估计朝向差又达到 2.66°、1.52°。本次未修改跟随算法或放宽验收，不能把这些结果解释为车能一直保持在容差内。

## 前期证据

以下链接固定到各阶段提交。历史测试数量和早期目录不代表当前要求。

- [规则与搭建](https://github.com/yuhao1118/frc-2027/blob/81e7db7fd3ea4e84de77439199484cd19ad76323/specs/20261217-agent-governance/report.md)核对配电、视觉、定位、OpMode 和状态表。现有 macOS 环境全局 ascope 0.1.1，实际使用 Node 22.23.2，doctor 返回 `ok=true` 和桌面端路径。指定不存在的路径返回 `APP_PATH`。单独编译无需安装。
- [初次无窗口验收](https://github.com/yuhao1118/frc-2027/blob/3e0a15f0eb071f7397c5b75f29e7bfa98323758e/specs/20261217-acceptance/report.md)六组 34/36 通过，两次 restart 在 179981.762 s、180668.777 s 报 `GATE_TIMEOUT`。单次约 4–10 秒，无 GUI 点击。检查环境冲突、回环端口占用与中断收尾。初始原型两次需手动结束，随后用独立进程退出。未验证 SIGKILL 和硬截止下的清理。
- [目录与终点重构](https://github.com/yuhao1118/frc-2027/blob/e329a995192b281f0121e355cf48fd941a683652/specs/20261218-simtest/report.md)复现了选 arc 却用直线终点也能过的问题。[独立终点检查](../../src/simtest/java/frc/robot/auto/AutoChecks.java)将目标数值误差与停车容差分开。该阶段六场景两轮 12/12 通过，9 种非法请求在启动前被拒。改动前 DriveIOSimTest 曾报轮速为负，单独重跑和后续构建通过，原因未定。检查终点不能区分终点相同的不同路形。
- [历史回放](https://github.com/yuhao1118/frc-2027/blob/3e0a15f0eb071f7397c5b75f29e7bfa98323758e/specs/20261217-acceptance/report.md#回放单列)比较 112 对输出，102 对一致、10 对有差异，另有 12 项未比较。调度事件、阶段、目标和视觉存在差异。原生重算可执行，输出等价性未通过。手柄阶段未重测回放。

## 截图来源与交付检查

从[运行入口](../../.agents/skills/frc-run/SKILL.md)及 Full、Lite 模板均可找到[报告截图要求](../../docs/guidance/acceptance.md#带图验收报告)。单跑 `simAcceptance` 或查数值无需启动 AdvantageScope。交付报告要用本次验收的 AdvantageScope 截图。

本次补充报告沿用上面的 SIM 记录，未重跑整车。用 `wpilog_query.py values` 复核电梯和最终版 8 次弧线日志，按使能到路线终态的连续采样核算稳定时间，并对照 JUnit 结果。在 AdvantageScope 27.0.0-alpha-6 中分别打开当时采集的三份源日志，用 `ascope time seek --absolute` 定位、`ascope data get` 核对字段，用 `ascope screenshot` 直接截取三张 PNG。采集结束后已关闭本次独立会话。

从 Git 暂存区单独导出任务目录并渲染 Markdown，三个相对路径都指向可读取的 PNG，逐一与 AdvantageScope 输出比对，文件内容一致。原始日志、CSV、试截图、临时布局和 JUnit 页面均未入库。

## 边界与交付

人工 SIM 此前仅验证 ds_socket 和 GUI 各自加载、启动和退出。未做全新工作站安装、人工使能、真手柄映射、实车、Windows 或 Linux 验证。2026 只验证独立输入，未跑其他队的完整 Robot。仿真进程已退出，5810 已释放。未改生产控制、轨迹、依赖、日志契约或 CI。按用户要求沿用原分支与 PR，未部署或合并。
