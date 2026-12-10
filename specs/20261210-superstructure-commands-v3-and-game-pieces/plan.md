# 实施计划

## 技术设计

### 文件去向

| 现在 | 迁移后 |
| --- | --- |
| `subsystems/superstructure/Superstructure.java` | `superstructure/Superstructure.java`：持有依赖和长期上下文，`buildRootGraph()` 汇总三组状态的命令与转移 |
| `CoralStageMachine.java`、`AlgaeStageMachine.java`、`StageContext.java` | 删除。出口条件改写为 `superstructure/CoralGraph.java`、`AlgaeGraph.java` 中命令的结束条件和转移 |
| `SuperstructureInputs.java` | 删除。按键改为 `DriverControls` 提供的 `Trigger` |
| `commands/superstructure/TeleopSuperstructureCommand.java` | 删除，由根图的状态命令取代 |
| `main` 的演示 `superstructure/Superstructure.java` 及其 5 个测试 | 被本流程取代 |
| `SuperstructureState`、`StageTargetResolver`、`MotionConstrainer`、`ArmElevatorTables`、`StageTiming`、`MaterialConfirmation`、`SelectionState`、`ReefStrategy`、`HeldPiece`、`ActionKey` | 移到 `superstructure/`，逻辑不变。`SelectionState` 和 `ActionKey` 的入参由输入快照改为布尔条件 |
| `subsystems/elevator/Elevator.java` | 以 `main` 的版本为基础，去掉演示用的 `moveTo`、`atGoal`，保留读输入、查询、`stop`，增加目标写入 |
| `subsystems/arm/Arm.java`、`subsystems/intake/Intake.java` | 实现 `Mechanism`。保留读输入、去抖、查询和输出记录；把“写请求再调 `updateControl()`”合并成一次目标写入 |
| `controls/DriverControls.java` | 增加机构按键的布尔查询和 `Trigger`，不再生成输入快照 |
| `controls/ControlBindings.java` | 保留默认驾驶、锁轮、重置前方。X 和方向键改为调用请求方法，移除电梯演示的绑定 |
| `visualization/HeldGamePieces.java` | 新增。从归属和机构角度算挂点和局部道具，提供两个 `Source` |

### 状态命令

每个状态一个命令，由共享的 `StageCommand` 承载，占用电梯、手臂和 intake 三个机构。

```text
进入  锁定 reef 侧，解析阶段目标，重置到位计时和物料计时        原 update 第 4 步
每周期  到位判定、物料更新、净空钳制、超时检查、滚筒输出、
        写三机构目标、记录日志                              原第 5 到第 13 步
结束  出口条件成立，先执行转入动作，再结束命令
```

每个状态的命令由一个工厂方法声明，写出它的退出条件和结束前的动作。例如地面取料在“intake 有料、放稳且观测有效”时结束，结束前把归属设为 `CORAL_INTAKE` 并结束送料计时。

`StageCommand` 不设退出钩子，所以状态之间交接时三机构的目标是连续的。`buildRootGraph()` 在状态机外面包一层命令：它等待状态机运行，自己被取消时让三机构零输出。禁用停车仍由 `RobotContainer.modeChanged()` 负责，与现在一致。

### 转移表达

| 转移 | 写法 | 适用 |
| --- | --- | --- |
| 按键 | `state.switchTo(target).when(trigger)` | Idle 入口请求、松键、按住中再按键 |
| 完成 | `state.switchTo(target).whenComplete()`；带按键条件时用 `whenCompleteAnd(trigger)` | 到位、物料确认、清空确认 |
| 全局 | `machine.switchFromAny(动作状态).to(target).when(trigger)` | 取消、切模式、切侧、故障 |

`when` 按上升沿触发，离开状态后条件的历史不会复位。如果进入状态时条件已经为真，这条转移之后不会再触发。因此每条按键转移的条件在进入状态时都必须为假，由下面三条保证：

- **入口请求和“按住中再按键”的条件带上“到位”或“接受请求”标记。** 两者在进入状态时都为假。
- **Idle 和 Rest 进入后的第一个周期把“接受请求”置假，之后置真。** 故障恢复进入 Idle 时请求键可能仍被按住，这样处理后它在下一个周期仍能触发。
- **松键条件写成“动作键未按住”。** 进入状态的前提是该键正被按住。

同一状态的多条转移按原判定顺序声明。

### 转移对照表

Coral 的 14 个状态。“Idle”指按当前模式和归属选出的 Idle 状态；“完成标记”指等所有动作键松开后才接受新请求。

| 状态 | 出口，按判定顺序 | 下一状态 | 结束前的动作 |
| --- | --- | --- | --- |
| CORAL_IDLE | 空载时按 RT、A、Y，依次判定；持 Coral 时按 LT；Coral 在手臂时按 LT | GROUND_INTAKE、ARM_SOURCE、SOURCE_INTAKE；L1 为 PRE_TROUGH，其余为 PRE_TRANSFER；L1 为 REVERSE_HANDOFF，其余为 PREPARE_SCORE | 无 |
| CORAL_GROUND_INTAKE | 松开 RT；intake 有料、放稳且观测有效 | Idle；PRE_HANDOFF | 后者设置归属 `CORAL_INTAKE`，结束送料计时 |
| CORAL_PRE_HANDOFF | 松开 RT；到位 | Idle；HANDOFF | 无 |
| CORAL_HANDOFF | 松开动作键；到位、手臂有料且观测有效 | Idle；按住 LT 且档位不是 L1 时为 PREPARE_SCORE，否则为 Idle | 后者设置归属 `CORAL_ARM`，结束送料计时；回 Idle 时置完成标记 |
| CORAL_ARM_SOURCE | 松开 A；手臂有料且观测有效 | Idle；Idle | 后者设置归属 `CORAL_ARM`，结束送料计时，置完成标记 |
| CORAL_SOURCE_INTAKE | 松开 Y；intake 有料且观测有效 | Idle；PRE_TRANSFER | 后者设置归属 `CORAL_INTAKE`，结束送料计时 |
| CORAL_PRE_TRANSFER | 松开动作键；到位 | Idle；HANDOFF | 无 |
| CORAL_REVERSE_HANDOFF | 松开 LT；intake 有料且观测有效 | Idle；PRE_TROUGH | 后者设置归属 `CORAL_INTAKE`，结束送料计时 |
| CORAL_PRE_TROUGH | 松开 LT；到位时按 RB | Idle；TROUGH | 无 |
| CORAL_TROUGH | 松开 RB；确认无料 | Idle；Idle | 后者清归属，置完成标记 |
| CORAL_PREPARE_SCORE | 松开 LT；到位时按 RB | Idle；START_SCORE | 无 |
| CORAL_START_SCORE | 松开 RB；到位 | Idle；PLACE_SCORE | 无 |
| CORAL_PLACE_SCORE | 松开 RB；到位且满足距离门：L2、L3 要求已退到安全放置距离，L4、L1 没有 | Idle；AFTER_SCORE | 等待距离期间确认无料时清归属 |
| CORAL_AFTER_SCORE | 松开 RB；归属为空且到位 | Idle；Idle | 确认无料时清归属；回 Idle 时置完成标记 |

Algae 的 13 个状态。“Idle”同样按当前模式选择，持 Algae 时为 ALGAE_REST。

| 状态 | 出口，按判定顺序 | 下一状态 | 结束前的动作 |
| --- | --- | --- | --- |
| ALGAE_IDLE | 空载时按 RT、Y、A，依次判定；持 Algae 时按 LT | PRE_GROUND、PRE_GET、DESCORE；目标为 Processor 时为 PRE_PROCESSOR，否则为 PRE_BARGE | 无 |
| ALGAE_PRE_GET | 松开 Y；到位 | Idle；GET | 无 |
| ALGAE_GET | 松开 Y 且手臂无料；手臂有料且观测有效 | Idle；POST_GET | 后者设置归属 `ALGAE_ARM`，结束送料计时 |
| ALGAE_POST_GET | 松开 Y；到位 | Idle；Idle | 后者置完成标记 |
| ALGAE_REST | 归属为空；持 Algae 时按 LT | ALGAE_IDLE；目标为 Processor 时为 PRE_PROCESSOR，否则为 PRE_BARGE | 无 |
| ALGAE_PRE_GROUND | 松开 RT；intake 放下且稳定 | Idle；GROUND | 无 |
| ALGAE_GROUND | 松开 RT，或手臂有料 | EXIT_GROUND；EXIT_GROUND | 手臂有料且观测有效时设置归属 `ALGAE_ARM`，结束送料计时 |
| ALGAE_EXIT_GROUND | 松开 RT；到位 | Idle；Idle | 后者置完成标记 |
| ALGAE_DESCORE | 松开 A | Idle | 无 |
| ALGAE_PRE_BARGE | 松开 LT；到位时按 RB | Idle；SCORE_BARGE | 无 |
| ALGAE_SCORE_BARGE | 松开 RB；确认无料 | Idle；Idle | 后者清归属，置完成标记 |
| ALGAE_PRE_PROCESSOR | 松开 LT；到位时按 RB | Idle；SCORE_PROCESSOR | 无 |
| ALGAE_SCORE_PROCESSOR | 松开 RB；确认无料 | Idle；Idle | 后者清归属，置完成标记 |

协调状态的逻辑原样保留，只换宿主：

| 状态 | 结束条件 | 下一状态 | 结束前的动作 |
| --- | --- | --- | --- |
| CANCEL | 到位 | Idle | 提交待处理的模式和选择，置完成标记 |
| SIDE_CHANGE | 依次完成：当前侧到位、抬到竖直并到位、提交新侧、新侧到位 | Idle | 在竖直位置切换手臂侧，置完成标记 |
| 停止状态，日志名仍为 `FAULT_LATCHED` | 遥控使能、所有动作键已松开且出现新请求 | Idle | 清除故障锁存 |

从所有动作状态出发的全局转移，停止状态除外：

| 触发 | 目标 | 说明 |
| --- | --- | --- |
| 按下 B | CANCEL | |
| X 请求且带有待处理的模式 | CANCEL | 在 Idle 中不转移，由 Idle 的命令直接提交 |
| 方向键请求且带有待处理的选择 | CANCEL | 在 Idle 中不转移，由 Idle 的命令直接提交 |
| 按下 Back | SIDE_CHANGE | |
| 机构断连，运动或物料超时 | 停止状态 | 记录故障原因 |

### 输入绑定

手柄键位沿用当前 worktree 的布局。

| 输入 | 作用 | 进入流程的方式 |
| --- | --- | --- |
| RT、A、Y、LT、RB | 取料、准备、得分的动作键 | `Trigger` 作为根图的转移条件 |
| B | 取消 | 全局转移的条件 |
| Back | 切换手臂侧 | 全局转移的条件 |
| X | 切换 Coral 和 Algae 模式 | `onTrue` 绑定调用 `requestModeToggle()` |
| 方向键 | Coral 选 L1 到 L4；Algae 选 Barge、Low、Processor、High | `onTrue` 绑定调用 `requestDpad(方向)` |
| 左肩键、L3、Start | 慢速、锁轮、重置前方参考 | 保持现有绑定 |

`DriverControls` 的 `Trigger` 建立在每周期记录的快照上。请求类的绑定只在遥控使能且手柄已连接时生效，与现在的“仅在遥控且已连接时处理输入”一致。

### 禁用、故障与重新使能

- `Superstructure` 长期存在，记下上一次根图是否被取消。首次构图从 Idle 开始，之后的构图从停止状态开始。
- 自动模式下停止状态的结束条件不成立，根图停在那里。
- 机构断连、运动超时和物料超时都进入停止状态，三机构零输出，故障原因写入日志。
- 首次使能待机时手臂保持竖直向上，这个标记放在长期上下文里，不随根图重建而丢失。

### 机构接口

| 机构 | 保留 | 新增或调整 |
| --- | --- | --- |
| Elevator | `readInputs`、`positionMeters`、`velocityMps`、`connected`、`stop`、`handleDisabled` | `applyGoal(米)`：按行程限幅后下发位置目标 |
| Arm | `readInputs`、去抖后的 `hasObject`、位置与速度查询、`rollerStatorCurrentAmps`、`connected`、`handleDisabled` | `applyGoal(弧度, 滚筒状态)`；`lastRoller` 改为返回最近一次下发的滚筒状态 |
| Intake | `readInputs`、`hasCoral`、`isDownAndStable`、位置与速度查询、`connected`、`handleDisabled` | `applyGoal(弧度, 滚筒状态)` |

三个机构的输出记录字段不变。

### 道具来源

`HeldGamePieces` 是纯计算类，不持有 IO，只读本周期已记录的归属、电梯高度、手臂角度和 intake 角度。

| 来源 | 日志键 | 挂点 | 有道具的条件 |
| --- | --- | --- | --- |
| intake | `GamePieces/Coral` | intake 滚筒和居中滚筒的中点，随 intake 角度翻转 | 归属为 `CORAL_INTAKE` |
| 手臂，Coral | `GamePieces/Coral` | 手臂两组轮子的中点，随手臂角度和电梯高度变化 | 归属为 `CORAL_ARM` |
| 手臂，Algae | `GamePieces/Algae` | 同上 | 归属为 `ALGAE_ARM` |

挂点的装配尺寸与 `RobotVisualizer` 共用。局部道具放在挂点原点，管子的长轴沿挂点坐标系的 Y 轴，与滚筒的轴平行。`RobotContainer` 把三个 `Source` 交给 `GamePieceVisualizer`：手臂上的 Coral 和 Algae 是两个日志键，各占一个来源。

### 实施顺序

1. 变基并处理冲突，得到两个变基后的提交。
2. 完成机构层、输入层、根图、测试和文档，提交为迁移提交。变基后的代码带着 v2 的写法却只有 v3 依赖，无法单独编译，所以变基与迁移之间不提交。
3. 增加道具来源、测试和文档，提交为道具提交。
4. 跑完测试计划，写验收报告。

## 改动对应

| 需求 | 涉及文件或行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001 | 分支、`vendordeps` | 变基到 `main`，按 3.1 的取舍处理冲突 | test-plan T1 |
| FR-002 | `subsystems/elevator`、`arm`、`intake` | 实现 `Mechanism`，合并目标写入 | T1、T2 |
| FR-003 | `superstructure/` | `buildRootGraph()` 定义全部状态与转移，删除旧宿主和阶段机 | T1、T3 |
| FR-004 | `CoralGraph`、`AlgaeGraph`、`CoordinatorGraph` | 按对照表声明命令结束条件和转移 | T3 |
| FR-005 | `DriverControls`、`ControlBindings` | 按键改为 `Trigger` 和请求方法 | T1、T3 |
| FR-006 | `opmode/`、`RobotContainer` | 经 `RobotOpMode` 调度根图 | T3、T4 |
| FR-007 | `Superstructure`、各机构 | 停止状态与 `modeChanged` 停车 | T3、T4 |
| FR-008 | 根图外层命令 | 交接不停输出，根图被取消才停车 | T3 |
| FR-009 | `recordOutput` 调用 | 字段集合不变 | T5 |
| FR-010 | `HeldGamePieces`、`RobotContainer` | 两个 `Source` 交给 `GamePieceVisualizer` | T6、T7 |
| FR-011 | `ControlBindings`、README | 保留 worktree 键位，移除演示绑定 | T1、T7 |
| FR-012 | README、ARCHITECTURE、AGENTS、`docs/reference` | 按迁移后的结构更新 | 文档审读 |
