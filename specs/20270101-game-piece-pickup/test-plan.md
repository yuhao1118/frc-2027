# 测试计划

**已批准的验证计划。**主证据是同一个 Auto 的两个结局。公开权重另验一张实拍，回放沿用成功运行的同一份源日志。

## 预算与准备

按[项目预算](../../docs/guidance/spec-driven-development.md#验收预算)，MacBook Air、JDK 25、依赖和原生工具链就绪时预计共约 3 分钟，累计最多 5 分钟。相邻[视觉避障报告](../20261230-vision-dynamic-obstacles/report.md)的构建、整车、回放和对照共约 2 分 11 秒。估计本次普通构建检查 60–80 秒，两个整车工况 25–40 秒，单图推理 10–20 秒，回放和判读 30–40 秒。计入过程核查、取证及必要复测。记录云电脑实际平台和用时，若超过预算列明剩余缺口。

确认 JDK、桌面物理库和可用端口。SIM 前清除 `AKIT_LOG_PATH` 与 `HALSIM_EXTENSIONS`，NT 5810 不与其他 SIM 并行。每个工况用自己的新日志和运行参数，核对运行的是本工作树。通过模拟驾驶站选择蓝方和 Auto `practice-cycle`，设备预热、取得精定位再启用。沿用现有 `PathfindScenarios.cycle`，不直接调命令或塞入球坐标。

## 两个整车结局

| 用例 | 运行入口 | 必须观察到的结果 |
| --- | --- | --- |
| T1 移球后完成一轮升降。FR-001 至 FR-006 的闭环部分 | `./gradlew simAcceptance -Pworld=practice -Pscenario=pathfind-cycle -Pcondition=pickup -Dfrc.sim.vision.streams=false` | 起点经原生寻路到原工位并停稳，才开始近场跟踪。A 横移后，最新目标和实际控制点均改变。车按 A 的新位置停稳，随后一次上升和下降、各自收到本次 ready，成功退出并停车。 |
| T2 锁球后丢失。FR-003 至 FR-006 的故障部分 | `./gradlew simAcceptance -Pworld=practice -Pscenario=pathfind-cycle -Pcondition=pickup-lost -Dfrc.sim.vision.streams=false` | 锁定并驶向 A 后将 A 移出画面，B 仍有效。收到失配新帧即撤销驱动请求，按失败退出，随后实测停车。不得换球、继续追旧点、回退到固定工位升降、发出本轮上升请求或报告成功。 |

**判读顺序**

1. 交叉核对 DS 选择、`Pathfinding/Result`、原工位位置与速度、`PracticeCycle/Stage`。复用现有寻路净空和健康检查。不得从起点直接追球。仅拾取工况在寻路结束时完成原停车判定，默认练习保留原终点持续检查。
2. 对齐虚拟相机实际曝光时刻的球心真值、`Vision/Frames/RobotDetections`、`RobotState/GamePieces/fuel`。用运动中多拍曝光和其间无新帧的周期区分历史投影和跟车漂移。确认 A、B 独立可见，且球未写入车辆障碍。从 SIM 真值独立推导目标坐标，不用控制输出反证自己。
3. 核对锁定对象、`Assist/FinalPose`、`Assist/TargetPose`、控制点变化次数、速度及实测车位。脚本让 A 在锁定后横移 18 cm，需看见显著超出 2 cm 更新门槛的控制点变化和同向实际位移。只改日志、仍停在首点或追 B 均失败。停车真值应接近 A 最终位置沿车头后退 0.85 m 的点，应明显比旧停车点更贴近新停车点。记录投影误差、延迟和峰值速度作为诊断。
4. 首次上升前核对原定点连续到位 150 ms，交接时业务层按既有 3 cm、1.5°、0.10 m/s、0.12 rad/s 复核。沿用工位许可和原电梯反馈、模型高度及速度判据。按请求身份和状态变化计数，不能按持续多拍的状态值计数。T2 区分发现丢失、下达零速和物理制停，禁止以相机尚未交付的未来帧要求提前停车。

队员有图形桌面时，可在同一入口手动复现。运行 `./gradlew run -Pworld=practice -PsimInput=gui -Pcondition=pickup "-Dfrc.sim.pose=3.259,0.0215,180"`，选蓝方和 `practice-cycle`，等定位就绪后启用 Auto。自动验收与手动复现使用同一生产 OpMode。若未实际使用 GUI，报告单列。

## 补足整车不能证明的部分

- **真实图像，FR-001。** 从[调研的固定提交](research.md)取得 TFLite 和未经标注的真实照片，记录来源、文件摘要、运行时版本和预处理。按模型量化参数缩放补边，检查框格式、置信度、类别、去重及坐标还原。留下一张结果图或原图像素框和分数。至少一颗肉眼可辨的 Fuel 被类别 0 的正确框覆盖，置信度达到拟用阈值。没有可靠实拍、推理失败或结果不符时如实标记。单图不推断召回率，模拟类别或置信度不能抵作真实推理。
- **普通回归。** 合并运行 `./gradlew build :simChecks -PtestTier=required -Pspecial=drive,course,vision,state,pieces,mechanism,world --continue`。在现有测试中检查挂点与场地组同时发布，空帧与无新帧、乱序、断连、超龄和重置的差别，保险杠投影，以及动态噪声不反复重建、重定点不重启超时、取消无成功结果、原定点保持纠偏。已有覆盖直接复用，避免逐项再开整车场景。
- **同版 REPLAY，FR-002 至 FR-006。** 停 SIM 后单独执行 `AKIT_LOG_PATH="/绝对路径/T1源日志.wpilog" ./gradlew run`，不带任何仿真选项。核对新生成的 `_replayed.wpilog`，用 `python3 scripts/wpilog_query.py replay-compare /绝对路径/对应_replayed.wpilog` 比较同文件两组输出。检查启动用途、曝光、场地球、跟踪目标、结果与请求顺序，单列未配对字段、截尾和差异。真值仅用于源日志判读。回放无法验证新物理动作。
- **结构与文档。** 从 `practice-cycle` 顺读至任务选球、直接对位、上层请求，反查相机输入、位姿历史和两种来源各自的发布时刻。按新增说明能找到 Fuel 镜头和操作。相邻反例为默认固定工位与 `avoid` 原车辆检测，均不应启动拾取。更换镜头不改 Drive，更换业务动作不改投影。
- **未承诺。** 云端尚未验证 CPU 推理、构建及整车运行能力。无真实协处理器、镜头标定、丢帧分布、球遮挡概率、真车电梯和实际抓取效果的证据。无实车执行授权，不部署、不驱动硬件。验收数字中的搜索范围、滞后、变化量和误差均为本训练场的工程假设，依据日志复核。
