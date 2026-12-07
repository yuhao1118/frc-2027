# 1778-2025 手动 Superstructure 验收报告

r7 在 r6 之上加 SIM 默认自动物料事件：取料/转运/得分连续送料约 0.5 秒后自动写入 `blocked`/`clear`，用户接 Xbox 只按动作键即可跑完整 Coral L1–L4 与 Algae processor/barge 得分，不再每步切 GUI。r7 SIM/REPLAY 验收完成，待用户最终验收。r6 历史验收（135 测试 / 7 段 SIM / 9 张截图）保留在第 7 节，标识为 r6 历史结果。

## 1. r7 验收结论

✅ **r7 SIM/REPLAY 验收完成，待用户最终验收。** 默认自动物料已可只按 Xbox 动作键跑完整得分。

- 普通测试 142 项全通过（0 failures / 0 errors / 0 skipped；新增 `MaterialSimulationTest` 7 项，旧 135 项保留）
- 4 段 r7 SIM 场景全通过，request-audit `failure_count=0`，三轴 `max_request_goal_error=0.0`
- 原生 REPLAY 3029 共同时间戳 / 105 字段无不一致，`Robot/Components` 3028 共同样本误差 0.0
- 7 张 r7 AdvantageScope 截图覆盖 Coral 四档高度与 Algae 两种得分准备态

实车 commissioned=false；实体 USB Xbox、真实 Windows DriverStation、Windows/Linux、实车未运行。自动三段（coral/algae/interruptions）经官方 HALSIM WebSocket 注入 DriverStation/Joystick 按钮输入，NT 只读，脚本不写任何 SimDevice；manual 单独经官方 HALSIM WebSocket 关闭 `sim:material/automatic` 并手动改变 `blocked`/`clear` 验证空载与卡料。两类输入均为仿真注入，不是实体 DS/Xbox 实测。

### 用户操作入口

接 Gamepad0 + 使能 Teleop。Coral 动作键：**RT/A/Y 取料**（RT 地面、A 臂源站、Y 源站 intake），**Dpad 选档**（Up=L4 / Left=L3 / Down=L2 / Right=L1），**LT 准备 + RB 得分**。Algae 先按 **X 切模式**，再 RT 地面/Y reef 取、Dpad Left=Processor/Right=Barge（Up/Down 选取料高度）、LT 准备 + RB 得分。刚使能若处于 FAULT_LATCHED，先松开动作键再按一次 **B** 回 Idle。默认自动物料无需切 GUI；如需手动测卡料/空载/超时，在 SIM GUI 把 `sim:material/automatic` 设为 false 恢复手动 `blocked`/`clear`。

## 2. r7 SIM 验证结果

### 2.1 普通测试

`JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk ./gradlew spotlessApply build` BUILD SUCCESSFUL，142 项全通过（[r7-build.log](../../.trae/verification/1778-2025-superstructure/r7-build.log)）。

r7 新增 `MaterialSimulationTest` 7 项（连续送料 0.4s 不触发/0.6s 触发、未实际送料不触发、停止送料重置计时、手动模式取消计时保留状态、转运完成后 IDLE 保持、AFTER_SCORE 仅 arm SLOW_OUT 后触发、ALGAE_PRE_GET 不自动抓料）。旧 135 项作为 r6 历史计数保留，r7 未改动其逻辑。

### 2.2 r7 场景

4 段场景中 coral/algae/interruptions 三段经官方 HALSIM WebSocket 输入 DriverStation+Joystick 按钮，NT 只读，脚本不写任何 SimDevice；manual 单独关闭 `sim:material/automatic` 并手动改变 `blocked`/`clear` 验证空载与卡料。所有 request-audit `failure_count=0`，三轴 `max_request_goal_error=0.0`，8 组件恒定。

| 场景 | 完整请求帧 | 故障原因 | 说明 |
| --- | --- | --- | --- |
| coral | 3005 | DISABLED 67 | RT 地面取→handoff→L4、A 臂取→L3、Y 源站 intake→handoff→L2、RT 取→L1 reverse handoff→trough，四档都清空 HeldPiece 回 Idle |
| algae | 1522 | DISABLED 62 | Y reef 取→Processor、RT 地面取→Barge，均确认持 ALGAE_ARM 再出料到 NONE |
| interruptions | 1607 | DISABLED 176 | A 实际送料约 0.1s 后分别松键、B 取消、DS 禁用；0.8s 后 blocked=false、clear=true、HeldPiece=NONE，无迟到事件；恢复后 A 取→L2 仍完成 |
| manual | 1291 | MATERIAL_TIMEOUT 36 + DISABLED 69 | 送料中切 automatic=false，未完成自动事件取消，空载触发 MATERIAL_TIMEOUT；再手动 blocked=true 确认 Coral，L4 出料保持 blocked=true 触发 MATERIAL_TIMEOUT。两个物料超时均为预期 |

故障原因说明：

- DISABLED：每段场景的启动、收尾和主动禁用；自动三段（coral/algae/interruptions）没有未预期故障。
- manual 的 MATERIAL_TIMEOUT：手动模式故意制造的卡料超时，是预期结果。

### 2.3 物料事件延迟

默认 0.5s 事件，观测采样 20ms + NT/HALSIM 异步，自动事件延迟范围约 0.48–0.53s。这是**事件延迟**（送料持续多久后写入物料事件），不是整个机构动作 0.5s 完成。manual-audit 的 0s 是手动操作直接写传感器，不纳入自动延迟统计。

### 2.4 r7 原生回放

源 [r7-coral.wpilog](../../.trae/verification/1778-2025-superstructure/r7-coral.wpilog) 经 `AKIT_LOG_PATH` 原生回放为 [r7-coral_replayed.wpilog](../../.trae/verification/1778-2025-superstructure/r7-coral_replayed.wpilog)（[r7-replay-runtime.log](../../.trae/verification/1778-2025-superstructure/r7-replay-runtime.log)）。比对结果（[measurements.json](../../.trae/verification/1778-2025-superstructure/r7-replay-measurements/measurements.json)）：

- 3029 共同时间戳，105 字段 0 不一致、无缺字段
- `Robot/Components`（8 项 Pose3d[]）3028 共同样本 max_error=0.0
- REPLAY metadata 确认 RobotMode SIM→REPLAY、HardwareConfigured=false

REAL/REPLAY 不创建 `MaterialSimulation`，原始传感器仍由 `Logger.processInputs` 恢复，控制重算一致。

## 3. r7 截图证据

7 张截图均来自 r7 源日志，经 AdvantageScope 3D 渲染截取，位于 [screenshots-r7/](../../.trae/verification/1778-2025-superstructure/screenshots-r7/)。每张标注操作、SystemState、源日志、绝对秒与相对首帧时间（[r7-screenshot-captions.json](../../.trae/verification/1778-2025-superstructure/r7-screenshot-captions.json)）。这些是 r7 截图，与第 7 节 r6 历史截图分开。

### 3.1 Coral 转运与四档高度

RT 地面取 Coral 后转运阶段，arm roller=In 持续送料。

SystemState=CORAL_HANDOFF，源 `r7-coral.wpilog`，2682797.794555s（+3.904s）。电梯 0.845m / arm 0.0 / intake 0.0。

![ground_handoff_feeding](../../.trae/verification/1778-2025-superstructure/screenshots-r7/ground_handoff_feeding.png)

转运完成持 CORAL_ARM 后，LT + Dpad Up 准备 L4，电梯升到 L4 高度、臂到 AboveScoreCoral。

SystemState=CORAL_PREPARE_SCORE，源 `r7-coral.wpilog`，2682800.304198s（+6.413s）。电梯 1.382m / arm -2.795rad（≈-160°，左侧）/ intake 0.0。

![l4_prepare](../../.trae/verification/1778-2025-superstructure/screenshots-r7/l4_prepare.png)

A 臂源站取 Coral 转运后，LT + Dpad Left 准备 L3。

SystemState=CORAL_PREPARE_SCORE，源 `r7-coral.wpilog`，2682807.254463s（+13.364s）。电梯 0.785m / arm -2.795rad / intake 0.0。

![l3_prepare](../../.trae/verification/1778-2025-superstructure/screenshots-r7/l3_prepare.png)

Y 源站 intake 取 Coral 转运后，LT + Dpad Down 准备 L2。

SystemState=CORAL_PREPARE_SCORE，源 `r7-coral.wpilog`，2682815.273892s（+21.383s）。电梯 0.382m / arm -2.795rad / intake 0.0。

![l2_prepare](../../.trae/verification/1778-2025-superstructure/screenshots-r7/l2_prepare.png)

RT 地面取 Coral 转运后选 L1，reverse handoff 把料送回 intake，进 PRE_TROUGH。

SystemState=CORAL_PRE_TROUGH，源 `r7-coral.wpilog`，2682823.33349s（+29.443s）。电梯 0.966m / arm -0.0015rad / intake 0.443rad（25.4°，翻到 Trough）。

![l1_prepare](../../.trae/verification/1778-2025-superstructure/screenshots-r7/l1_prepare.png)

### 3.2 Algae 两种得分准备

Y reef 取 algae 持 ALGAE_ARM 后，LT + DpadLeft 准备 processor。

SystemState=ALGAE_PRE_PROCESSOR，源 `r7-algae.wpilog`，2682881.821104s（+7.813s）。电梯 0.509m / arm 5.038rad（≈+289°）/ intake 0.0。

![algae_processor_prepare](../../.trae/verification/1778-2025-superstructure/screenshots-r7/algae_processor_prepare.png)

RT 地面取 algae 持 ALGAE_ARM 后，LT + DpadRight 准备 barge。

SystemState=ALGAE_PRE_BARGE，源 `r7-algae.wpilog`，2682887.78112s（+13.773s）。电梯 1.395m / arm 3.479rad（≈+199°）/ intake 0.0。

![algae_barge_prepare](../../.trae/verification/1778-2025-superstructure/screenshots-r7/algae_barge_prepare.png)

## 4. r7 运行入口

### 交互 SIM

```bash
cd /Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/1778-2025-superstructure
JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk \
  HALSIM_EXTENSIONS="$PWD/build/jni/release/libhalsim_gui.dylib" \
  ./gradlew run -Dfrc.sim.pose=2,2,0
```

使能 Teleop 后默认自动物料生效，只需 Xbox 动作键。`run` 是持续进程，代码变化后先停旧再重启。

### 重放 REPLAY

```bash
cd /Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/1778-2025-superstructure
JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk \
  AKIT_LOG_PATH=.trae/verification/1778-2025-superstructure/r7-coral.wpilog \
  ./gradlew run
```

用 AdvantageScope 打开 [r7-coral_replayed.wpilog](../../.trae/verification/1778-2025-superstructure/r7-coral_replayed.wpilog) 或源日志对比。

### 手动物料开关

默认 `sim:material/automatic=true`。在 SIM GUI 设为 false 后恢复手动 `sim:arm:rollerBlocked/blocked` 与 `sim:intake:linebreak/clear`，用于卡料/空载/超时测试（r6 手动物料流程见第 7.2 节，均以 automatic=false 为前提）。切到手动取消自动计时但保留已有物料状态。

### 资产与分支

- Custom Assets 父目录选 `dashboards/advantagescope/assets/`（含 `Robot_1778_2025/`，8 组件 config.json + 9 GLB）
- 用官方 AdvantageScope 27.0.0-alpha-6，本任务应用位于 [AdvantageScope.app](../../.trae/verification/1778-2025-superstructure/AdvantageScope.app)
- 分支/worktree `feature/1778-2025-superstructure` 保留供验收；2026-12-07 用户授权 rebase 最新 main 并本地提交，复验记录见第 8 节。

## 5. r7 实现要点

`MaterialSimulation` 仅 SIM 装配（`RobotContainer` 构造 `mode == SIM` 时创建），在 `beforeScheduler` 的 `controls.update` 后、机构 `readInputs` 前推进。它按上一周期 SystemState 和实际 roller 输出判断送料，连续 0.5s 后通过官方 `SimDeviceSim` 按名称取得既有 IOSim 输入句柄写入 `sim:arm:rollerBlocked/blocked` 与 `sim:intake:linebreak/clear`，不改公开 IO 接口和 Assembly 签名。

`automatic` 默认 true，false 恢复手动。未完成计时随送料停止/状态改变/禁用/手动取消；完成物料状态保持，不在 Idle 随意清空。不直接设置 `HeldPiece`/`HasObject`/电流——这些仍走现有读取与算法。构造边界 `requireNonNull` 取句柄，内部不重复 null 防御。

## 6. r7 技术核对

### 环境

- 日期 2026-12-07，spec r7
- 平台 macOS（Darwin 27.2.0）
- WPILib 2027.0.0-alpha-8，CTRE corvus 26.70.0，AdvantageScope 27.0.0-alpha-6
- 源码、测量与截图均来自本 worktree `feature/1778-2025-superstructure`

### 未运行项

- 实车 COMBAT_A/B：commissioned=false，Phoenix IO 类已存在而未实车 commissioning
- 实体 USB Xbox / 真实 Windows DriverStation：本机未接实体 USB Xbox；r7 SIM 输入分两类——coral/algae/interruptions 三段经官方 HALSIM WebSocket 注入 DriverStation/Joystick 按钮输入，NT 只读，脚本不写任何 SimDevice；manual 单独关闭 `sim:material/automatic` 并手动改变 `blocked`/`clear` 验证空载与卡料。两类均为仿真注入，非实体 DS/Xbox 实测
- Windows/Linux：仅 macOS 本机验证，Windows/Linux 未运行，设计仍跨平台

---

## 7. r6 历史验收（历史结果，保留备查）

> 以下为 r6 历史验收材料，非 r7 新运行。r6 计数（135 测试 / 7 段 SIM / 2650 共同周期 / 9 张截图）是历史结果，不冒充 r7 新运行。r6 手动物料流程均以 `automatic=false` 为前提。

### 7.1 r6 架构与改动

三机构（电梯、手臂、intake）各为唯一资源子系统，Superstructure 是纯协调器。位置控制分三层：Superstructure/MotionConstrainer 算好目标与 effective 写入子系统、Phoenix IO 配置并下发请求（控制器本身执行 MM/PID）、结构仿真 IO 推进 WPILib 物理模型并回填反馈。

| 层 | 职责 | 实现要点 |
| --- | --- | --- |
| 子系统（Elevator/Arm/Intake） | 唯一资源持有者，接收 requested/effective | effective 由 Superstructure/MotionConstrainer 算好后写入子系统，不是子系统自己算 |
| Phoenix IO（\*IOPhoenix） | 配置、下发请求、读取反馈 | 控制器本身执行 MM/PID；REAL/SIM 同一请求与读取路径；apply StatusCode 检查；按电机独立请求健康 |
| 结构仿真 IO（\*IOSim） | 读 CTRE SimState 电压，调 WPILib 结构模型积分，再把位置/转速回填 SimState | 继承对应 Phoenix IO 共用配置/请求/读反馈；blocked 冻结结构位置、Phoenix 算电流；DIOSim 回填 linebreak |

r6 关键修正：

- **电梯 kP 换算改正**：旧版误用除法造成单位/增益幅值错误，改为乘法 `kP(V/m) × metersPerMechRotation = 70 × 0.11969 = 8.3786 V/mechRot`。
- **三机构 REAL/SIM 同一 MotionMagicVoltage 请求路径**：删除 SimIO PositionVoltage 近似与 kD 阻尼；arm 重力用 native Arm_Cosine（kG=0.33、offset=-0.25），不需外部 withFeedForward。
- **滚轮开环**：arm roller DutyCycleOut、intake roller/centering VoltageOut。料件检测靠电流 debouncer（arm）和 linebreak（intake），不靠滚轮位置闭环。arm roller J=0.0001（结构估算），使空载电流在 0.15s 去抖窗口内回落；intake roller/centering J=0.002 不变。
- **jam 用 blocked 冻结**：SimDevice `blocked=true` 冻结结构位置、回填零转速，Phoenix 原生电流识别堵转；不注入/保持 25A。25A 仅用于 Fake IO 反例单测。

### 7.2 r6 验证结果

#### 普通测试

`./gradlew build` BUILD SUCCESSFUL，135 项全通过（r6 历史计数，r7 为 142）。Superstructure 相关用例：SuperstructureTest 23 项、MotionConstrainerTest 12 项、StageTargetResolverTest 11 项、ArmIOSimNoLoadCurrentTest 1 项。旧版 134 条并非全是 PositionVoltage 近似测试——仅相关 4 项 Phoenix SIM 测试改为 `resumeTiming` + `Timer.delay(10ms)` 推进官方 CAN 时序，另新增空载/blocked 测试。

#### r6 SIM 场景

7 段场景（r6 历史计数）经官方 HALSIM WebSocket/DriverStation/Joystick/SimDevice 输入，NT 只读。所有 request-audit `failure_count=0`，三机构 `max_request_goal_error=0.0`。

| 场景 | 完整请求帧 | 故障原因 | 说明 |
| --- | --- | --- | --- |
| full | 2564 | DISABLED 137 | 代表流程：取料→转运→换侧→取消→故障恢复→Coral L4 得分→Algae 取/processor |
| jam | 1017 | MATERIAL_TIMEOUT 3 + DISABLED 66 | 卡料：blocked=true 冻结 roller，2s 物料超时→FAULT_LATCHED |
| source | 373 | DISABLED 67 | Coral Y source intake→PRE_TRANSFER→HANDOFF |
| trough | 532 | DISABLED 35 | Coral L1 reverse handoff→PRE_TROUGH→TROUGH |
| pending | 662 | DISABLED 67 | Dpad 动作中改选触发 CANCEL 安全回收 |
| arm-source | 451 | DISABLED 70 | Coral A arm source intake |
| algae-extra | 1537 | DISABLED 70 | Algae 全路径：reef 取/descore/ground/processor/barge |

full 场景经过 18 个 SystemState（含 FAULT_LATCHED），代表流程覆盖 Coral 取转放/换侧/得分与 Algae 取/processor。稳定区间（代表流程）：电梯 max error ≤0.001m（容差 0.03m）、arm max error 0.0223279426rad ≤0.0224rad（容差 0.1rad）、intake max error = 0（仅出现在采集的 Up 收起稳定区间，不概括整个运动）。以上为 r6 实测代表流程，不等于所有 L2/L3 实机流程都已测过。

#### r6 原生回放

源 `ctre-final3-full.wpilog` 与 REPLAY `ctre-final3-full_replayed.wpilog` 比对结果（r6 历史计数）：2650 共同时间戳，105 字段无不一致（mismatches=0）、无缺字段；`Robot/Components`（8 项 Pose3d[]）2649 共同样本 max_error=0.0；Superstructure 输出 2563 共同样本 max_error=0.0；源末尾额外时间戳未纳入共同周期比较。REPLAY metadata 确认 RobotMode SIM→REPLAY、HardwareConfigured=false。

### 7.3 r6 截图证据

9 张截图均来自 `ctre-final3-full.wpilog`（r6 历史截图，位于 [screenshots-final/](../../.trae/verification/1778-2025-superstructure/screenshots-final/)），经 AdvantageScope 3D 渲染截取。模型电梯居中并与 intake 平行，8 组件 9 GLB 是简化展示资产。每张单独标注操作、SystemState、源日志、绝对时间与相对首帧时间。

#### 电梯低/高与 intake 姿态

使能 teleop 后收起到 PreHandoff。SystemState=CORAL_IDLE，源 `ctre-final3-full.wpilog`，2601028.744059s（+3.080s）。电梯 0.915m / arm 0.0015rad / intake 0.0rad（Up 收起）。

![coral_idle_stable](../../.trae/verification/1778-2025-superstructure/screenshots-final/coral_idle_stable.png)

RT 地面摄入 Coral，intake 翻到 Down 126°，roller=In。SystemState=CORAL_GROUND_INTAKE，源 `ctre-final3-full.wpilog`，2601029.333365s（+3.669s）。intake 2.192rad / arm 0.0 / 电梯 0.915m。此图也是 intake roller/centering 配对的第一帧。

![ground_intake_down](../../.trae/verification/1778-2025-superstructure/screenshots-final/ground_intake_down.png)

Dpad Up + LT 准备 L4，电梯升到 L4 高度，臂到 AboveScoreCoral。SystemState=CORAL_PREPARE_SCORE，源 `ctre-final3-full.wpilog`，2601032.224008s（+6.560s）。电梯 1.382m / arm -2.795rad（≈-160°，左侧）。

![left_side_l4_prepare](../../.trae/verification/1778-2025-superstructure/screenshots-final/left_side_l4_prepare.png)

#### 换侧与臂右

Back 切侧经 SIDE_CHANGE 到右侧后，臂到 +160°。换侧路径：当前侧 safe → 最近 Up（±π 等价角）→ 新侧 safe；跨侧段不穿越 Down0，起点可来自 Idle Down、完成后可回 Idle Down。SystemState=CORAL_PREPARE_SCORE，源 `ctre-final3-full.wpilog`，2601038.244242s（+12.580s）。电梯 1.382m / arm +2.793rad（≈+160°，右侧）。

![other_side_l4_prepare](../../.trae/verification/1778-2025-superstructure/screenshots-final/other_side_l4_prepare.png)

#### 滚轮前后配对

CORAL_HANDOFF 转运阶段 arm roller=In 持续旋转。第一帧 SystemState=CORAL_HANDOFF，源 `ctre-final3-full.wpilog`，2601030.214118s（+4.550s）。

![handoff_feeding](../../.trae/verification/1778-2025-superstructure/screenshots-final/handoff_feeding.png)

第二帧 SystemState=CORAL_HANDOFF，源 `ctre-final3-full.wpilog`，2601030.263600s（+4.600s），两帧相差 49.5ms。arm roller 实际角度 -61.1782rad → -82.3625rad，mod 2π 差 -2.3347rad，画面可见旋转。

![handoff_rollers_second_time](../../.trae/verification/1778-2025-superstructure/screenshots-final/handoff_rollers_second_time.png)

CORAL_GROUND_INTAKE 阶段 intake roller 与 centering 持续旋转，第二帧（上图 ground_intake_down 为第一帧）相差 110ms。SystemState=CORAL_GROUND_INTAKE，源 `ctre-final3-full.wpilog`，2601029.443443s（+3.779s）。intake roller 从 -103.495rad 到 -139.129rad，centering 从 -114.904rad 到 -161.145rad，两者累计角度都在减小。mod 2π 差分别为 +2.065rad 和 -2.258rad，符号不同是采样时朝向差，不是转动方向不同。

![ground_intake_rollers_second_time](../../.trae/verification/1778-2025-superstructure/screenshots-final/ground_intake_rollers_second_time.png)

#### Algae 持料与得分

Y reef 取 algae 后 ALGAE_REST 持料。blocked=true 冻结 roller，角度 -1119.987rad 保持到 processor 准备；不是 AlgaeIdle 空转。SystemState=ALGAE_REST，源 `ctre-final3-full.wpilog`，2601050.683246s（+25.019s）。电梯 0.382m / arm 3.129rad（≈+179°）。

![algae_retained_rest](../../.trae/verification/1778-2025-superstructure/screenshots-final/algae_retained_rest.png)

持 ALGAE_ARM + LT + DpadLeft 准备 processor。SystemState=ALGAE_PRE_PROCESSOR，源 `ctre-final3-full.wpilog`，2601051.883173s（+26.219s）。电梯 0.509m / arm 1.235rad（≈+71°）。

![algae_processor_prepare](../../.trae/verification/1778-2025-superstructure/screenshots-final/algae_processor_prepare.png)

### 7.4 r6 位置控制参数

- 电梯 kP = 70 V/m × 0.11969 m/mechRot = 8.3786 V/mechRot（乘法，旧版除法造成单位/增益幅值错误）
- arm kP=80 V/rot, kV=0.1 V/(rot/s), kG=0.33 native Arm_Cosine, GravityArmPositionOffset=-0.25
- intake kP=160 V/rot, gearing=75.7202
- arm roller J=0.0001（结构估算），intake roller/centering J=0.002

Superstructure 输出字段定义见 [日志契约](../../docs/reference/logging.md)。

## 8. main 同步复验

2026-12-07，任务分支 rebase 到 `main` 的 `1baadee`（官方 Phoenix 底盘仿真改造）。仿真键盘配置保留 main 的设置窗口和本任务完整 Xbox 映射，驾驶输入保留 main 的零死区读取。上文 r7 日志和截图来自 rebase 前的验收；本节记录新基线复验。

完整构建首次暴露测试时钟状态问题：机构测试结束时暂停 HAL 时钟，新增 `DriveIOSimTest` 未恢复时钟，导致采样时效断言失败；单独运行该测试通过。GLM 在每个底盘测试创建设备前补 `SimHooks.resumeTiming()`，保留原断言、容差和生产代码。

修正后 `./gradlew spotlessApply build` 142 项全通过。四段 SIM 再次完成，三轴请求与目标误差均为 0，8 组件持续输出：

| 场景 | 完整请求帧 | 请求核对错误 |
| --- | --- | --- |
| coral | 2980 | 0 |
| algae | 1543 | 0 |
| interruptions | 1638 | 0 |
| manual | 1245 | 0 |

新 Coral 源日志的原生回放有 2983 个共同周期、105 个字段，全部一致且无缺字段；`Robot/Components` 2982 个共同样本误差为 0。新基线证据保存在 [rebase-1baadee](../../.trae/verification/1778-2025-superstructure/rebase-1baadee/)，其中 [measurements.json](../../.trae/verification/1778-2025-superstructure/rebase-1baadee/measurements.json) 记录逐字段结果。此次复验未重新拍摄截图，实体手柄与实车仍待验收。
