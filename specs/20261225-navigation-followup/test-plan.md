# 验收计划

## 流程走读

以下是流程文档和模板的静态走读。程序验证另列在[验收报告](report.md)。没有用新会话检验规则执行率。

| 输入 | 正常入口与预期 | 本次结果 |
| --- | --- | --- |
| 先要求精简，随后加三桩，再只讨论提速 | 根 AGENTS §0 → 开发指南 §4 → Full 模板 → 需求完整性。保留菜单目标、列出数量冲突和提速仍缺的部分 | M 和 P 分开，保留两种数量方案，原 FR-9 至 13 均能追到任务和验收 |
| Lite 只明确撤回一个按钮功能，第二个功能未提 | specs/AGENTS → 开发指南 §4 → Lite 修订记录。记录第一个的撤回依据，第二个继续保留 | 两个模板都要求写受影响项去向，没有要求重抄整份历史 |
| 询问为什么能重置、仅比较一个备选或查看进度 | 根规则 → 先找当前任务。解释即可，不把疑问升级成实施授权 | 保留原确认状态。提出移除建议才写 D 候选，仍需评审 |
| 批准范围内更正错别字，或独立新任务 | 修正与再评审、先找当前任务。原审批边界和 Fast path 不变 | 不增加审批轮次，不把无关工作的要求复制过来 |

## D 驾驶

实施后在独立工作区使用 JDK 25。运行前清除 AKIT_LOG_PATH 和 HALSIM_EXTENSIONS，核对端口及人正在使用的仿真。未获交回时不停止现有会话。

1. `./gradlew build simChecks simScenarios`。真输入快照仍能记录 Start 与 LB。用 RobotContainerTest 和 DriveAssistTest 在蓝、红、未知及重新连线后检查前推、右推、转向。蓝方 +X、−Y，红方 −X、+Y。车头 0°、±90°、180°，将请求转回场地坐标后方向一致。按 Start 不打断 TeleopDrive，不改变位姿、参考或其他命令。旧命令的正向断言换成不变性断言。
2. D2 选中时 LB 单独、与 Start 同按、跨禁用按住均不改变参考。只选 D1 时验证 LB 按住转车身、松开恢复联盟视角。保持 RB 低速、Y 保向、A 优先、断连停车，沿线纵向通行、横向和转向接管阈值不变。覆盖直对、Back、超时、切模式和重新按键。
3. 执行 `./gradlew simAcceptance -Pscenario=teleop`，补充同一航向下按键前后比较与朝向改变后的场地位移判据。用下方接管场景复核。看 Driver 输入、ForwardDirection、Scheduler/Events、Drive/Request、RequestedVelocity、FusedPose 与独立真值。停车不能只看旧速度值。
4. 新日志用 `AKIT_LOG_PATH="/本次实际路径/source.wpilog" ./gradlew run`，用项目 wpilog_query.py replay-compare 核对同输入控制、事件和停车。旧日志用本次 861433.317086 s 附近的记录；D1 重算不应再出现重设命令和偏移，D2 的历史 LB 不再切换。逐段说明预期分歧及后续影响，未触发的对照片段要一致。留存改前改后证据。
5. 人工复核由驾驶员在本机 DS 连接 127.0.0.1，0 号手柄，蓝方。改变车头朝向后观察同向推杆的场地位移，再试 Start、LB、保向和 Back。记录是否实际操作。未测的平台不填通过。

## M 菜单

- 用 `./gradlew run -PsimInput=ds "-Dfrc.sim.pose=5,4,0"` 及 gui、无输入、`-PsimWorld=2025` 各查原生名称、数量和 ID。先连 DS、后连、重连、带旧选择冷启动均查。M1 另试拟议 `-PpracticeAuto=three-post "-Dfrc.sim.pose=1.2,4,0"` 及错误参数。M2 普通训练场两项可切换。用 `pathfind-menu` 核对短程首次发布与重连均只显示单目标，旧选择不得触发三桩。三桩和单目标预览无残留，切换不移动模型。
- 断言 11 个旧 Auto 在日常 SIM 均不可执行，未选、无效 ID、禁用不运动。核对原九项 Utility、手动模式以及 r2 的训练和 SIM 入口。`./gradlew jar` 检查单一包和备份，`./gradlew jar -PpracticeBuild=practice-v3` 应明确拒绝原参数，不能把 SIM 开关带进实车。实际客户端由人确认，列出自动化无法证明的部分。
- 下列整车检查保留原场景，另按[原测试 E、H](../20261224-dynamic-pathfinding/test-plan.md)核对旧例程、Schema 1/2、标准和开放、历年双入口与回放。不能用 scenario 的全菜单证明普通 DS 已精简。

```sh
./gradlew simAcceptance -Pscenario=pathfind-auto "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-teleop "-Dfrc.sim.pose=9.8,4,0"
./gradlew simAcceptance -Pscenario=pathfind-cancel "-Dfrc.sim.pose=5,4,0"
./gradlew simAcceptance -Pscenario=pathfind-three-post "-Dfrc.sim.pose=1.2,4,0"
./gradlew simAcceptance -Pscenario=example
./gradlew simAcceptance -Pscenario=course-select -Pcourse=double-eight
```

## 从 PR #24 继承的验收条件

继承 [r6 的 G–M](https://github.com/yuhao1118/frc-2027/blob/ecf3c13f0d51dc4fbec557adeb395607a9012fae/specs/20261224-dynamic-pathfinding/test-plan.md) 和 [r9–11 记录](../20261224-dynamic-pathfinding/report.md)。下表为核查时恢复的判据。r2 的桌面入口见[标准场景](../../docs/reference/verification-scenarios.md)和[试验卡](../../docs/guidance/drive-validation.md)。

| 编号 | 最少要证明什么 |
| --- | --- |
| W | 开始、途中、结束前注入空数组、缺角、过期、非有限、无效航向和定位健康但原始数据无效。检查发令前停车、无索引异常、无成功残值。另测跨 ±π、零行程、超时、取消 |
| R | 针对原失败 5f59bf5f 同格重按复测，旧候选不得驱动车辆，也不能靠放宽起点误差消除超时。按里程计时间、视觉、主循环 10 ms、真值与估计、供电档和原始电流查首个异常。保留失败率与复测，区分仿真丢时 |
| U、B | 查模式同名、缺项、歧义、2026 拒绝、八项电压命令独立退出。换场不清缓存，部署地图、备份和布局同源。用 2025 穿桩起终点合规但中段穿 Reef 反例验证拒绝。旧例程按原模式和 ID 回放 |
| S | r6 候选约 6 × 4 m，从 (6.3,3.1) 到 (9.9,3.1)，只见当地标签。测八个几何起点、三组摆位、动静态边界、车角越界、盲区、制动证据缺失和接管。保持 1 s 等路、14 s 总时限、25 cm 跟偏保护、5 cm 净距及稳定停车。尺寸未获实车验证 |
| T、C | 转向正反小角、大角与回中，行走独立正反 2 m 候选。看参考、反馈、时间、超调、电流、限流和滑移。配置组合、单位、许可、复位、取消、回退逐车核验。缺采样和稳速段不拟合 |
| P、H | 逐次记录规划、行驶、稳定耗时和成功率，比较中位数、最慢值、误差和散布。变化小于散布或其他指标退步不采纳。保留单变量抓地变化、独立折返复核和回退例。两种停车动作独立外测共至少十次，逐次列 5 cm、2° 和失败，不用仿真代替 |
| F、V | 双联盟、错图、失准、动作失败、最多 32 点复杂任务和控制器时序单列。真实接入和核心段按门与里程对齐，独立记录用于验证，跨平台和未达到的极限分开 |

r1 评审时只做了历史核查、旧日志取证和静态文档检查。实施后的普通测试、SIM、REPLAY、平台与未测项见[报告](report.md)。部署、真实操作与电气激励均须另获授权。

## r2 追加的验收入口

- R 在原 RoutePlannerTest 的隔离进程内用两次真实坐标作对照，加上错起点、错终点和不合格中间候选，再跑 pathfind-cancel 和独立单点。记录原异常与每次复测，检查线程仍为一个、回放零个。
- R、W、T 在原生仿真设备上确认九路原始时间和八台电机的闭环反馈都在更新，原始对时在 15 ms 内，供电有效。对照同种子手动样本的完整周期、原始有效数、时间差与丢时。补跑分轴、长短程、接管、三桩、固定训练和辨识取消，回放对照 Linux 失败和本机样本。保留失败，单次通过不代表持续稳定。
- U、B 对照原生模式列表、按模式选择、同名回放和拒绝条件。默认打包和桌面 2025、practice 交替，检查文件和地图，实车不部署。切到 2025 默认时，`pathfind-menu` 随默认布局，`teleop` 不指定场地须拒绝，加 `-PsimWorld=practice` 便应通过。固定四项分别查预览、启动、取消、缺文件及错场，保留例程和旧档回归。
- S 用短程参数跑 pathfind-auto、pathfind-teleop 和取消，查八个边界样本及三种偏摆、遮挡与制动证据，逐段复核净距、轨迹到真值与真值停车。普通长程和三桩复跑。
- T、C 先跑电压对照，核对 Utility 隔离、正反向、过零、时效、取消与保护。四组合检查准入，单列可实际启动的模式及缺失依据。P、H 按上表保留每次记录及失败。统一执行 build、simChecks、simScenarios，选取新日志走 REPLAY 和 AdvantageScope。外场、真实硬件、未测平台与 F、V 单列。
