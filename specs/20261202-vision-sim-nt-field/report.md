# Spec 交接记录

> 历史验收。这里的工具结果仅对应当时版本，旧生成与检查入口已由 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 替代。

日期：2026-12-02。当前分支为 refactor/module-assembly，代码基线 f551e260ff5f3cfd6c80205cda1ba87a0b77ec27。本次只新增任务文档；既有 .vscode/settings.json 与 handoff.md 改动保留。

交接复查时另有视觉/定位/测试及 tuning.md 的并行修改。本任务未编辑这些文件，也未验收这些修改；spec 已避免恢复旧过滤阈值、残差门槛和旧 REPLAY 装配。

## 证据与状态

- Houston 远端 event-Houston 为 dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7，已用 git ls-remote 核对；本地同名分支较旧，相关视觉源码与远端一致。
- 当前 PhotonVision 固定为 dev-v2027.0.0-alpha-2-90-g36248706。Field2d、NT 发布与单标签算法依据为本机已缓存的对应版本 sources.jar。
- 前一轮比较运行了现有视觉、定位、物理相关 15 个普通测试，全部通过。它们验证当前旧实现；本次尚未实施的新 NT 路径、地图和新增场景均未验收。
- 没有运行交互 SIM、REPLAY 或真实设备验证；没有提交、推送或部署。

## 文档校验

`python3 tools/check_documentation.py` 通过：19 个活跃文档及 3 份仪表盘结构。该脚本不覆盖新增 spec，另行校验本任务 6 份 Markdown 的本地链接及代码围栏，全部通过。

已运行 ai-doc-writing 的 shape_scan.py。它报告候选信号，结果按以下两轮复查作人工判断；实施结果由执行 agent 追加，不覆盖基线记录。

## 首次文档复查

第一轮检查事实与实施范围：区分 Field2d 调试对象和正式场地，说明当前历史航向来源及 LOWEST_AMBIGUITY 的保守航向语义，约束 NT 故障迁移和重复生成。

第二轮按只持有用户要求与文档的执行者视角复查：发现并行过滤/融合改动后刷新相关描述，删除 4 m 单标签硬上限和“异常必被残差拒绝”的验收断言，明确保留最新规则。拆分地图发布及生命周期长段落，把验收条件改为清单。

执行者可据步骤表复述：真值曝光 → 延迟/故障 → NT 发布 → 真实 IO 读取 → 记录/过滤/融合；地图仅展示，重建/回放不遗留生产状态。此项是文档审稿视角的复查，不冒充用户或其他 agent 已完成复述。

| 规则 | 结论 | 依据或处理 |
| --- | --- | --- |
| G1 | 未命中 | 开头明确 NT、地图与用户新增的质量优先策略，以及独立真值约束。 |
| G2 | 未命中 | 按用户指定问题展开概念、算法比较、实现与验收。 |
| G3 | 未命中 | 本次只增加质量选择，排除新 PnP 数值算法、单标签自动初始化、标定、遮挡和 vendor 修改。 |
| G4 | 未命中 | 说明航向偏置、歧义比与绝对误差区别、NT 异步交付和双重调度。 |
| G5 | 未命中 | 主 spec 五个主章，质量指标与分支集中第 2 节，源码与执行清单分文件保存。 |
| G6 | 未命中 | 手工查句法，保留具体技术对象与条件。 |
| G7 | 不适用 | 用户复述尚未发生，不将其列为通过；提供短交接摘要。 |
| G8 | 未命中 | 本节记录事实审查与独立执行者视角复查。 |
| G9 | 未命中 | G/P/T 各项都有结论，命中项记录处理。 |
| G10 | 未命中 | 六份文件都服务于实施交接，没有排期或组织流程。 |
| G11 | 未命中 | 表格分别承担对象、算法分支、条件取舍与运行顺序。 |
| G12 | 未命中 | 主文解释与约束，research 原始依据，test-plan 验收操作。 |
| G13 | 未命中 | 主 spec、test-plan 为 P0；research、plan 为 P1；任务/报告为交接记录。 |
| P1 | 未命中 | 开头直接交代改动与目的。 |
| P2 | 命中 | 接受 API 名称和文件导航留在实施章节；目标读者需据此执行，完整代码移至 research。 |
| P3 | 命中 | 接受部分连续表格；对象表、分支表、取舍表、步骤表回答不同问题。 |
| P4 | 未命中 | 概念用对象表，算法用分支/对比，依赖关系用 Mermaid。 |
| P5 | 命中 | 为相机身份/所有权加入必要第二层；不为流程契约制造第三层。 |
| P6 | 未命中 | 质量优先判断加粗，无密集高亮或引用结论。 |
| P7 | 未命中 | 主阶段只写组首行，每行一个对象/动作。 |
| P8 | 未命中 | Markdown 用行内字段与研究文件中的完整代码关联。 |
| P9 | 未命中 | 文首已解释 Field2d、VisionSystemSim、PnP、歧义、area、时间；扫描未识别短标题“名词”。 |
| P10 | 未命中 | 条件表横向比较两个项目。 |
| P11 | 未命中 | 数据流表覆盖生产、传输、融合和显示的职责及失败。 |
| P12 | 未命中 | 有近/远与低/高歧义、相同比值不同绝对误差、reset 分离、6°/0.31 m 与重复生成例子。 |
| P13 | 命中 | 已拆分显示时刻描述及分号串联的验收段落。 |
| P14 | 命中 | 已拆分三个长段落；字段契约清单保留完整条件。 |
| P15 | 不适用 | 本地 Markdown 保留 Mermaid，无飞书画板转换。 |
| P16 | 命中 | 真实新地图未实施，保留指定内容与来源的 UI 验收截图位置，不伪造画面。 |
| P17 | 命中 | 接受描述性文档标题；正文五个主章、最多三层 Markdown 标题，附属材料独立。 |
| P18 | 未命中 | 实施/验证状态是明确事实，未知 UI 路径写成验收动作而非已知结果。 |
| P19 | 不适用 | 用户和仓库要求本地 Markdown，不转换飞书，不制作飞书呈现映射。 |
| P20 | 未命中 | 复查并行修改后重新检查事实、结构与整份任务文件。 |
| P21 | 命中 | 接受素色 Markdown，用户未要求彩色载体，不增加装饰性 emoji。 |
| P22 | 未命中 | 开头只给任务判断，版本在 report/research；未复制整段结论。 |
| T1 | 未命中 | 主数据流表覆盖完整流程；目标算法表包含完整 PnP、辅助、历史缺失及无解。 |
| T2 | 未命中 | research 收录真实读取类的完整源码；新流程是规格，不伪造未实施代码。 |
| T3 | 命中 | 接受简洁角色/动作/结果结构；不为每行制造设问或五种组件。 |
| T4 | 未命中 | 流程的输入、失败、时序与下一步入口均可定位。 |
| T5 | 命中 | UI 截图由执行 agent 实施后补入，明确来源及内容。 |
| T6 | 未命中 | 数据流有生产/读取融合/显示分组，Markdown 组首字段保留。 |
| T7 | 命中 | 采用适合本地实现规格的短表格，接受无分栏和表格内图片。 |
| T8 | 未命中 | 两轮自检和扫描已完成，未把机器候选视为通过证明。 |

## 质量优先修订

用户要求可靠单标签优先于历史航向辅助。本轮同步 spec、plan、tasks、test-plan 与 research；之前“保留原单标签策略”的交接范围已经被本轮要求替代。

读取时工作区 HEAD 为 deb33c18a2e0255b0a0c6c428d8f8f997b73db39。并行视觉简化任务已进入提交，本轮仍只修改本任务文档。

第一轮核对 PhotonTrackedTarget / PnpResult / PhotonCameraSim 源码，确认 ambiguity 为相对误差比、area 为图像占比、单标签不直接携带绝对重投影误差。移除“航向辅助一律更优”的目标判断。

第二轮从执行者视角检查分支：新增可靠完整单标签的独立航向融合、高歧义辅助不被 WeakSingleTag 误拒绝、-1 不变成 0、质量选择与实际求解对应同一标签。同步无历史、阈值边界、远处低歧义与旧日志兼容测试。

质量判据已由用户定为只使用 ambiguity，默认阈值 0.2。距离仅用于连续融合降权与诊断；移除此前的距离切换条件、多规则选型任务和未决状态。

本轮项目文档检查通过：20 个活跃文档及 3 份仪表盘结构；本任务 6 份 Markdown 的本地链接和代码围栏校验通过。形态扫描后拆分开头、规则示例与实施范围长段落；其余候选按上表的技术规格边界处理。

没有修改机器人代码，也没有运行新增算法测试；此前 15 个通过项仍属于修订前实现。

本轮定稿复查：第一轮核对六份文件的判据与任务范围，删除距离切换条件和选型任务；第二轮检查远处低歧义仍用完整解、高歧义才辅助、同歧义并列按标签 ID，以及旧日志兼容。其余 G/P/T 项按上表继续适用。

## 实施结果

实施在任务分支 `feature/vision-sim-nt-field`（基线 deb33c1）上分四步小提交完成：

1. `6a10333` 单标签质量优先求解，策略化歧义过滤（`FrameObservation` 新增 `SINGLE_TAG_PNP`/`NO_SOLUTION`，保留 `LOWEST_AMBIGUITY` 供旧日志回放）。
2. `e83df07` `VisionIOPhotonVision` 接受外部 `PhotonCamera`，统一逻辑名。
3. `ef9ce71` 仿真经 NT 往返、标准 Field2d 与离群迁移（新增 `VisionSimProducer`，拆分生产/读取端，注册 NT Telemetry 后端）。
4. `d85281e` 文档同步（logging/AGENTS/ARCHITECTURE/README）。

### 命令与结果

```sh
./gradlew test --tests 'frc.robot.subsystems.vision.*' --tests 'frc.robot.localization.LocalizationTest' --tests 'frc.robot.simulation.PhysicsWorldTest'
./gradlew build
python3 tools/check_documentation.py
```

- 普通测试：全部通过，0 失败 0 错误。新增 `FrameObservationSolverTest`（5：可靠单标签优先、高歧义辅助/无解、无效歧义、最低歧义与并列按 ID、曝光时刻航向）、`VisionSimTest`（3：NT 单次消费、真值/估计分离、离群在传感器侧）；原有 `FrameObservationTest`/`VisionTest`/`PhotonPhysicsSimTest`/`LocalizationTest`/`PhysicsWorldTest` 保持通过。
- `./gradlew build`：成功（含 checkstyle、verifyJavaStyle、spotless）。
- `tools/check_documentation.py`：通过，20 个活跃文档及 3 份仪表盘结构。

### 已验证行为（自动测试）

- 观测经 NT：`VisionSimTest.ntRoundTripDeliversEachFrameOnce` 证明首批帧经 `submitProcessedFrame` 发布后由 `VisionIOPhotonVision.getAllUnreadResults` 读取，排空后再次读取不重复。
- 三相机身份：`PhotonPhysicsSimTest` 保持三台相机 `cameraIndex` 互异、等时刻跨相机保留；逻辑名（`front-left` 等）统一用于日志与去重。
- 质量优先：`FrameObservationSolverTest` 覆盖多标签缺失时可靠单标签（`SINGLE_TAG_PNP`、独立航向）优先于历史辅助；高歧义/无效歧义在无历史时无解，有历史才辅助（`HEADING_ASSISTED_SINGLE_TAG`、仅平移）；辅助取曝光时刻航向；多目标选最低歧义、并列按标签 ID。
- 阈值边界：`FrameObservationTest.reliableSingleTagAndHeadingAssistBypassWeakSingleTagGate` 验证可靠单标签与辅助解不被 `WeakSingleTag` 误拒，旧 `LOWEST_AMBIGUITY` 保持旧语义，`NO_SOLUTION` 单独拒绝。
- 真值分离：`VisionSimTest.fieldMapSeparatesTruthFromEstimate` 验证 reset 估计只改 `estimatedRobot`，机器人/相机随真值连续。
- 离群迁移：`VisionSimTest.outlierFaultOffsetsSensorPositionNotPhysicalTruth` 验证离群偏移施加在投影用相机位置、`PhysicsWorld` 真值不变。
- 资源释放：`VisionSimTest` 各用例 try-with-resources 关闭读取端 `PhotonCamera` 与生产端 `PhotonCameraSim`，无 static 全局 `VisionSystemSim`。

### 未验证项（诚实记录）

- 交互 SIM 仪表盘截图：本环境无图形界面，未运行 `./gradlew run` 实测 `VisionSystemSim-main/Sim Field` 在 AdvantageScope 等兼容 Field2d 仪表盘的实际可见路径与对象。代码已注册 `NetworkTablesTelemetryBackend` 并经 `Telemetry.log` 发布，但"可见"需在带 GUI 环境由用户补截图。
- REPLAY 字段兼容：无可用样本日志，未实测旧 `LOWEST_AMBIGUITY`/`independentHeading=false` 帧的回放语义。枚举按记录值恢复（新增值置于末尾，旧序号不变）；REPLAY 不重建生产端、不重跑 Solver，已由装配分支保证。
- 实车：未授权，不列入本次通过项。

没有提交、推送、部署或动真实电压。
