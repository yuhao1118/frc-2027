# 实施计划 · r2

## A1 让每一次跟随都有可信结果

- 在 opmode/auto/AutoFactory 保留 command(name) 入口，已登记路线即使缓存为空也进入统一的跟随失败路径。未知名称停止并记录原因。Hold 保留自己的逻辑，开始时覆盖旧成功。已选路线缺失与未知选择使用不同的 Reason。
- commands/drive/FollowTrajectory 在 run 开始清除本次进度、门序号、原因和结果。先核对联盟、缓存和首个样本，再检查 PoseState.healthy()，全部成立才按首段策略 resetPose。每次 step 在推进 follower 前再次检查 healthy，失效即停车、返回 FAULT，恢复不自动续跑。沿用 UNKNOWN_ALLIANCE、TIMEOUT、CANCELLED、SUCCESS。禁用/抢占优先按调度取消处理，已完成的终态不被取消清理覆盖。
- Auto/Result 保留单段含义。Auto/Reason 表示本次的 NONE、UNKNOWN_ROUTE、MISSING_TRAJECTORY、EMPTY_TRAJECTORY、POSE_UNHEALTHY、UNKNOWN_ALLIANCE、GATE_TIMEOUT、REQUEST_FAILED、DISCONTINUITY 或 CANCELLED。每段从 RUNNING 开始。不发布固定两段组合的额外日志，路线代码须按每一步的结果决定是否继续。

## A2 让电梯的请求和完成能配对

1. 在 Elevator 保留基础命令内已经存在的复位、稳定计时与超时。公开只读查询，复位资格从已记录 initialized、connected、resetTimedOut 取，故障使用原有 Fault。保留 Elevator/AtGoal 的瞬时容差语义，在文档明确它没有稳定计时。不要再调用一次 Debouncer.calculate。
2. 在 ElevatorContext 内沿用 pending/current 两个位置。给每次明确提交的请求持有一个轻量结果对象，由调用者保留引用读取，内部只保留当前和待处理项。用同一目标连续请求也产生不同结果。结果为待处理、执行中、已完成、拒绝、被替代、取消或故障，并附原因。它表示一次请求的结果，不驱动第二张图。现有手动 void 入口可忽略结果，自动入口返回只读结果。没有历史表、轮询日志或全局 ID 服务。
3. 复位中拒绝，松开重按语义不变。故障锁定只允许现有手动恢复入口，自动请求拒绝并带原因。后到请求覆盖未提交项时，旧项明确结束。运行中被换目标时旧项结束为被替代。图取消、禁用、重建均清理未决项，不复用终态。
4. 先用调度测试复现“动作自然完成与 pending 同拍”。按 alpha-8 语义把自然完成和运行中换目标分开。自然完成时结束旧项，保留 pending 交给 IDLE 消费。运行中转移时在退出回调提交并替代。可由基础命令在稳定完成时写一次只读完成标志，启动清零。条件与目标供应者只读，副作用在确定的生命周期回调完成。故障转移优先且停止时清 pending，不把故障误记成功。若无法复现，保留回归用例，避免仅因推测改图。
5. 例程撤回只能匹配自己仍在途的请求。由根图接收撤回，清除其待处理项或从运动转到原有 hold，取消或故障期间执行原有零输出策略。不得取消别人的新请求，不用 cancelAll。上层文件角色不新增，结果可作为上下文或 Superstructure 的嵌套类型。

## A3 统一表达，按动作判断

| 场景 | 必需条件 | 不依赖 |
|---|---|---|
| 启动跟随 | 已知联盟、有有效路线、定位健康 | 电梯、近期视觉、手柄 |
| 电梯自动请求 | 根图运行、已连接、无故障、复位完成 | 轨迹是否结束 |
| 过门准备 | 本段通过指定门且该门未消费，允许发请求 | 固定秒数 |
| 出发下一段 | 前段 SUCCESS、本次动作稳定完成、机构仍健康且在目标容差、定位健康 | 旧请求和显示状态 |

Superstructure 提供本流程的只读资格及首个阻塞原因。优先顺序为根图不可用、故障或断连、未复位、未处理、执行中、已失去目标容差、就绪。未请求时显示 IDLE。稳定完成属于一次历史结果，不能代替当前就绪。判断当前容差要对照该请求的目标，不能用 hold 后的新目标偷换。上层只读基础命令已有判断，不重复计时。当前动作失败或完成后失去条件进入明确失败，不再继续等待。

沿用原始输入和模块既有的 FaultReason、Initialized、Pose/Healthy、Vision/* 等。新增长期输出仅为 Superstructure/RequestStatus、Superstructure/BlockedBy 和 A1 的结果字段，变化时更新，清空也显式写入。在内存同步判定，控制不读日志或 NT。驾驶端按需订阅，日志保留细节。不增加周期 CAN 请求、每机构一组重复健康键或按动作名动态生成键。

### A3 整车健康显示

RobotContainer 创建 robotstate/HealthState，afterScheduler 末端用供应者读取本周期已有事实，保留最新不可变列表。只新增 RobotState/Health/Issues 一项固定 String[]，按固定顺序列出定位不可用、电梯断连或故障、相机断连、遥控时驾驶手柄断连。只读 PoseState 和已记录的机构输入及故障查询，无 IO 二次读取。电梯复位中是等待条件，缺少视野与相机断连有区别。禁用与自动时无手柄不报手柄故障。空数组只表示所检查项无异常，不能作为任何动作的许可。

内存每周期重算，同一组异常不重复构造告警文本。首次、内容变化和清空时立即记录。驾驶页只按需精确订阅这一项和 BlockedBy，建议 5 Hz 最新值。调试时才订阅对应模块。其他订阅端、NT 服务端调度和日志发布均影响总带宽，实际效果用同场景测量。故障瞬态以本地日志为准。

## A4 用 Commands v3 写具体路线

1. `opmode/auto/AutoFactory` 保留缓存、预览、单段 `command(name)` 和 Hold。删掉 `routine`、`Routine`、工厂对机构的依赖及三项例程日志。增加 `first(name, alliance)` 和 `next(name, alliance, previousEnd)`。同包的 `rejectUnknown(names...)` 只做出发前的登记名检查。从容器在运行开始时读一次联盟，预览仍跟随实时联盟。未登记的段（含 Hold）在组合开始前拒绝，缺文件、空样本、未知联盟和定位异常沿用原有原因。
2. `commands/drive/FollowTrajectory` 只负责一段。首段重置，续段按原有 settle 容差同时检查计划衔接和实际位置、朝向。用 `onGate(number, callback)` 为不同门绑定独立的一次性通知，序号从 1 开始，含末端 settle。每次运行按实际通过顺序触发，未过、超时和定位失效不通知。用 `abortWhen` 保留调用方提供的失败条件，在推进前和触发后均检查，防止拒绝后仍前进。跟随器不认识电梯。
3. 赛季时把具体顺序写进相应 OpMode。只在 AutoFactoryTest 演练。用无资源的原生命令依次 `await`，同时检查调度结果和 `FollowTrajectory.result()`。过门交给根图 `request`，缺门或失败则退出。首段停稳后仅在需要时用占有 Drive 的命令停车并限时等待，以本次 `Action.ready()` 和定位健康决定是否进入下一段。超时、禁用、抢占、失败均结束，仅撤回自己尚未完成的请求。根图和模式生命周期不变。
4. 不再另写步骤表、结果包装或通用编排器。用现有测试直线平移出相接段，测试等待 1 s。straight 与 arc 仍独立，部署目录不变。更新自动规则、测试场景和日志契约。前次验收记录保留为 r1 事实。
