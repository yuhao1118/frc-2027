# 子系统开发规则

本文件是全部子系统共享的开发规则。各模块 AGENTS 只补各自专属规则，机构接入详例由 [模块模板](../../../../../../docs/reference/module-template.md) 维护。

## 目录与职责

一个机构独立一个包，放在 `subsystems/<name>/`。文件按角色分工，IO 实现按设备和模式选择：

| 文件 | 职责 | 命名示例 |
|---|---|---|
| `Name.java` | 机构类，实现 `Mechanism`；基础动作由工厂方法返回 `Command` 并声明占用本机构；硬件访问只在 IO。不被命令占用的模块是普通类 | `Drive.java` / `Elevator.java`；`Vision.java` / `Lights.java` 是普通类 |
| `NameConfig.java` | 不可变参数；`combatA()` / `combatB()` 承载两台车差异 | `DriveConfig.java` |
| `NameAssembly.java` | 按运行模式装配 IO——实车建真实设备、仿真选对应仿真实现、回放留空 | `DriveAssembly.java` |
| `NameIO.java` + `NameIO<Backend>.java` | 设备输入输出边界 | `DriveIO` + `DriveIOCombatA`/`DriveIOCombatB`/`DriveIOPhoenix`/`DriveIOSim`；`ElevatorIO` + `ElevatorIOPhoenix`/`ElevatorIOSim`（Sim 继承真实 IO）；`VisionIO` + `VisionIOPhotonVision`、`VisionIOLimelight`（桌面设备层负责模拟曝光，两种后端沿用实车读端）；`LightsIO` + `LightsIOCANdle` |

回放 IO 不创建硬件，由 Logger 恢复输入。底盘的 A/B + Phoenix 共享后端是底盘的设备方案，不是所有模块的唯一实现——视觉、灯效等模块按各自设备选 IO 实现。Lights 任务通过租期仲裁，`WithLights` 保留被包装命令的资源要求，Lights 不成为任何命令的资源要求。

各机构共用、和赛题无关的代码放在 `frc/robot/lib/` 下，按用途分包，不放回 `subsystems/`：`lib/hardware/reset/LimitReset` 和 `AbsoluteEncoderReset` 是复位类，`PositionReset` 是它们共用的接口。独立模型用的 [HardStopSim](../../../../../../simulation/src/main/java/org/frcsim/physics/HardStopSim.java) 归仿真库，主工程不引用。

RobotContainer 是纯组合根：生产入口 `RobotContainer.create` 按运行模式调用各模块的 Assembly，唯一的构造器接收装配好的模块（`RobotContainer.Modules`），负责连接数据流、周期入口与关闭协调；测试用替身 IO 建好模块后走同一个构造器，不另写连接逻辑。手柄绑定在 `controls/ControlBindings`，自动命令工厂在 `opmode/auto/AutoFactory`，常驻灯效效果在 `Lights`，上层流程的根图在 `superstructure/Superstructure`。跨模块能力通过接口或供应者注入；机构 IO 不读取底盘、按钮或全局容器。

机构向上层流程提供基础命令和状态查询。基础命令用 `Mechanism.run(...)` 创建并声明占用本机构，每周期怎么动、何时到位、何时超时、何时出故障都写在命令里（例如去某个位置、保持、停止）；状态查询只提供上层流程要读的（例如是否出故障、位置读数），判断写在机构里。带时间的判断（例如稳定一段时间才算到位、运动超时）用 WPILib 现成的 `Debouncer`、`Timer`，不自己计时。写法见 [Mechanism.java.template](../../../../../../docs/reference/templates/Mechanism.java.template)。

行程两端有硬限位的机构，上电后先复位，位置读数才可信。判定、计时和写入零点的逻辑在 `lib/hardware/reset/` 的复位类里，不依赖电机厂商，机构不用重复实现。机构按设计选一种复位，真实 IO 实现 `PositionReset.Device`（输出电压、写入位置、读位置速度电流，用机构单位）并持有一个复位对象，在输入里报告 `initialized` 和 `resetTimedOut`；电机怎么接线留在 IO 里。复位由机构的基础命令每个周期推进，复位完成前不下发目标；复位超时按故障处理。

## 周期与运行模式

- 输入在 `beforeScheduler` 读一次并记录，本周期控制只用这一份；机构不重复读取或融合。
- `Drive` 创建并持有位姿估计器 `DrivePoseEstimator`。`drive.readInputs()` 更新里程计，`Vision` 读取输入时调用 `drive.addVisionObservation` 融合视觉（先里程计、后视觉），`Drive` 不缓存视觉观测。
- 需要位姿、速度或定位健康状态时读 `PoseState`（`robotstate/` 包，由容器创建）。`Drive` 每周期在视觉融合完成后向它发布一次，自己不对外提供这些读取；物理真值不读估计器。
- 运动命令退出时停止运动输出并释放使用的灯效句柄；机器人禁用时框架取消占用机构的命令，机构的退出钩子负责停车。灯效的联盟色/健康任务跨禁用持续，由 `lights/AGENTS.md` 维护。
- `Constants.MODE` 启动时确定，各模块 Assembly 据此创建设备。实车代号直接创建真实硬件；SIM 和 REPLAY 的底盘沿用 Combat A，机构和相机按 `RobotVariant` 装配。
- REPLAY 由 `Logger.processInputs` 恢复原始输入、控制重算；SIM 使用实际对应 IO。
- 后台采样只复制缓存入队；SIM Notifier 只推进选定的物理模型、回填设备并发布快照，控制与定位决策留在主线程。

- CTRE 机构按[模块模板](../../../../../../docs/reference/module-template.md)接入电气信号和供电上限。装配时注入共享 `PowerState` 与 `TalonFXLimitWriter`，提供只读 `powerUsage()`。调度后先由电源管理器发布，再由机构 `writeOutputs()` 读取，空闲和禁用同样执行。
- 后台写入的例外仅限 `TalonFXLimitWriter` 写入有变化或需要重同步的限流组。单台收紧限额失败后回到队尾，含首次最多 5 次。不得在后台读业务状态、算档位、发运动命令或写 Logger。

## 仿真边界

- **装配身份**由 `RobotVariant` 在启动时确定。桌面标准车只接电梯。SubZero 成组接入 [arm](arm/)、[intake](intake/) 和电梯，`ArmAssembly` 与 `IntakeAssembly` 拒绝实车模式。仅切换 2025 场地仍使用标准车。REPLAY 从车型输入恢复相同的手柄、相机和机构。

- **机构和环境**由 [仿真库](../../../../../../simulation/README.md)统一推进。机器人侧 Sim IO 交出已有厂商模拟端。车型装配根据实际电机输出更新轮轴、车身或独立机构，按受力与传感器模型回填设备。每个设备只用一个生产端。
- **唯一世界**由 [PhysicsLoop](../../../../../../simulation/robots/combat-a/java/frc/sim/combata/PhysicsLoop.java) 的 5 ms 回调推进。真实运动、碰撞和对手状态只供模拟传感器、环境响应、日志与验收。实车和 REPLAY 不建设备仿真或加载模型。
- **REAL/SIM 复用**：用继承或组合共用配置、请求、单位转换、信号读取；Sim IO 只连接相应物理模型与 SimState，不另写 PID/MM/Follower/设备限流，不把目标直接当反馈；共享控制层按相同逻辑运行。
- **设备创建边界**：SIM 可创建厂商桌面仿真设备（底盘 SIM 复用 CombatA 的 TunerConstants6766 创建原生底盘）；真实硬件仅 REAL 创建；REPLAY 不建设备；主周期顺序与线程约束不变。

闭环从共用 IO 下发请求，经官方设备仿真得到电压和电流，机构模型积分后回填 SimState。下周期仍由共用 IO 读反馈。底盘转矩来自实际转矩电流，配电用供电电流。

复位仿真走同一条闭环链：仿真 IO 继承真实 IO，复位逻辑完全沿用，仿真只补物理事实。行程限位由物理模型承担。标准车使用 WPILib 的电梯限位，SubZero 用 MuJoCo 的关节限位。堵转电流由官方仿真算出，不改写电流。上电时转子读数的零位偏置——回填转子位置时加一个固定偏置，复位时的 `setPosition` 把它抵消。

验收应确认经过同一配置/请求/反馈链，能发现配置/控制错误；理想运动模型只能验证上层逻辑，不可当 Phoenix 控制链验收。

## 设备相关文档

- 首次技术建议前完整读当前 worktree 对应文档。
- 委派子 Agent 时在 prompt 给出 worktree、根/子系统规则与所选文档路径，由子 Agent 自己读。
- 路径错误先定位当前 worktree 文件恢复；确认缺失/权限拒绝/读取不完整则报告缺口并暂停当前任务，只可继续独立无关任务。
- Full/Lite 记录采用的规则，Fast path 交付简述。

### CTRE 电机

| 任务 | 必读文档 |
|---|---|
| 普通 CTRE 机构（TalonFX 升降/滚筒/飞轮等） | [电机手册](../../../../../../docs/guidance/ctre-motor-best-practices.md) |
| 底盘生成/装配/标定回写/轮组参数源（含 DriveConfig） | 电机手册 + [底盘接入](../../../../../../docs/guidance/ctre-integration.md) |
| 仅整车物理模型 | 底盘接入 |

按 IO、设备依赖、控制请求和状态信号识别 Phoenix 运动设备；CAN 信号操作条件式见电机手册第 3 章。同一任务跨多类时合并所需文档。

不触发：纯轨迹/定位算法（`GatedTrajectoryFollower`/`DriveToPose` 容差）、仅 CANdle 灯效、纯相机视觉——这些在各模块 AGENTS 和对应 guidance 维护。

## 模块导航

[底盘](drive/AGENTS.md) · [视觉](vision/AGENTS.md) · [灯效](lights/AGENTS.md) · [模块模板](../../../../../../docs/reference/module-template.md) · [根 AGENTS](../../../../../../AGENTS.md) · [ARCHITECTURE](../../../../../../ARCHITECTURE.md)
