# 实施计划

Revision：r10（简单文档修正，用户授权"目标清楚的简单文档/入口调整直接实施最后验收"）。r9 完成手册选择原则与 Java 骨架 EnableFOC 示范修正。r10 子系统 AGENTS 加仿真边界短节 + module-template/development/手册 §5.2 入口同步；旧 r5-r9 历史结果保留，本轮检查待协调者完成。

## 1. 技术设计

### 1.1 手册定位与读者

`docs/guidance/ctre-motor-best-practices.md` 是本工程 CTRE 电机编程标准。读者按任务搜读对应章节。两类读者：

- **AI coding agent**：新增/修改 CTRE 运动设备配置、CAN 信号、控制请求前首次读完整手册（应用时重点查对应章节，同会话后续可只查章节），按 §1.7 记录位置在 Full/Lite 任务 plan 或 spec "技术方案" 写选择依据（Fast path 交付简述适用规则/改动/验证）；
- **队内开发者**：review CTRE IO 代码、排查电机异常、规划新机构时核对标准。

手册补 CTRE 设备编程层，不重复 `docs/ctre-integration.md`（底盘生成参数接入）和 `docs/reference/module-template.md`（机构结构模板）。手册正文按手册大纲写。

### 1.2 线程与状态边界

手册规则沿现有模块边界，不新增线程或基类：

- 主 100Hz 控制周期：读输入 → 定位 → 调度 → 输出；CTRE 控制请求留在对应 IO、沿现有调度/输出路径通过 `setControl` 下发；
- DAQ 回调（当前 250Hz）：项目要求只复制缓存测量入队，不在回调刷新硬件或运行定位融合；当前 getter 默认 refresh 与此要求的语义差异是 research 后续项（§4.1），不当作已满足事实；
- 配置（`getConfigurator().apply`/`optimizeBusUtilization`）：可阻塞 IO 初始化操作，装配期完整 apply；参数改变时在明确受控点只更新相关组并检查 `StatusCode`，不周期阻塞 apply/refresh/optimize 配置（指 `Configurator` 操作，不禁止 `StatusSignal.refresh`/`refreshAll` 周期输入刷新），不新建后台配置线程或重试框架。

### 1.3 版本与证据入口

手册开头固定一节"版本与证据入口"（第 1 章子节）：

- 当前 API：`vendordeps/Phoenix6.json` → `26.70.0-alpha-2`，`wpiapi-java` 26.70.0-alpha-2；
- 版本化 Maven 源码：`https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.70.0-alpha-2/wpiapi-java-26.70.0-alpha-2-sources.jar`；
- 本地缓存：Gradle 解析后在 `~/.gradle/caches/modules-2/files-2.1/com.ctre.phoenix6/wpiapi-java/26.70.0-alpha-2/` 下含 sources jar，可 `unzip -p <sources.jar> <类路径>` 核对符号（版本化 Maven 源码链接已足够，不依赖个人缓存绝对路径）；
- 官方概念文档（stable，可能含 CANivore 前提陈旧，以 jar 内符号为准）：status-signals / talonfx-control-intro / closed-loop-requests / motion-magic / control-requests / remote-sensors / configuration；
- changelog：`https://api.ctr-electronics.com/changelog.html`。
- 参考项目 AdvantageKit6766 使用 **Phoenix 26.2.0**（`vendordeps/Phoenix6-26.2.0.json`），版本化源码 `https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.2.0/wpiapi-java-26.2.0-sources.jar`；不可把参考项目 API 当本项目 API。

### 1.4 手册大纲（5 个一级章节，每章一句目的）

| § | 章节 | 目的 | 核心内容 |
| --- | --- | --- | --- |
| 1 | 适用与选型 | 确定用哪种控制请求 | 版本与证据入口；控制模式四维（目标×输出×规划×FOC/timesync）+ 拟议项目默认选择与例外（§1.5） |
| 2 | 配置与单位 | 初始化与单位 | `getConfigurator().apply` 阻塞 IO、装配期完整 apply、受控点只更新相关组+检查 StatusCode、不周期 apply/refresh/optimize 配置（指 `Configurator` 操作，不禁止 `StatusSignal.refresh`/`refreshAll` 周期输入刷新）、不新建后台配置线程；电流限制（Stator 控扭矩/加速、Supply 控电池取电、TorqueCurrent 峰值与 Stator 共同生效，厂商默认数字非通用安全值）；反馈物理转数比率与 SI 换算分开（`SensorToMechanismRatio`/`RotorToSensorRatio` 表达转数关系，上层 SI↔机构转数在 IO 边界一次转换） |
| 3 | CAN 与采样 | 信号发布频率按用途设，依赖信号不漏 | 信号依赖与发布频率（getXXX 默认隐式 refresh / getXXX(false) 不 refresh；refreshAll/waitForAll(0) 批量非阻塞刷新缓存 ≠ 总线新采样；非零超时阻塞不进 100Hz/DAQ；setUpdateFrequency 控制发布、同帧取最高看 getAppliedUpdateFrequency；optimizeBusUtilization(4.0) 默认降 4Hz 传 0 关，**条件式使用**——列依赖/诊断清单 → 显式设所需频率 → 核实实际频率/总线与数据时效 → 有负载/时效证据或明确负载预算收益才 optimize → 使用后复核依赖/实际频率/诊断；默认保留厂商普通诊断发布，按用途设频，必要依赖即使主控不读也须持续发布，高频诊断/SysId 需显式保留；现有 native Swerve 的 optimize 不改 Java 也不判错误）；**Follower 依赖信号**（跟输出不跟目标，复制 DutyCycle/MotorVoltage/TorqueCurrent，leader 对应信号靠设备持续发布，团队显式 setUpdateFrequency 配置所需频率，官方 ≥20Hz 底线，目标响应按机构决定；TorqueCurrent 不能用 StatorCurrent 替代）；**Remote/Fused/Sync CANcoder**（remote 须持续发布 Position/Velocity，同总线拓扑核实，Fused/Sync 启动融合时间受远端 Position 发布频率影响，未完成融合前不能启用依赖位置的软件限位/闭环，授权缺失厂商退 remote 不设计项目 fallback）；**SystemCore 总线观测**（简短实际结论：看各总线利用率、帧率、丢帧、信号时效；独立 CAN 线不等于内部吞吐完全独立；不把压力测试值当项目安全阈值或实车成绩） |
| 4 | 控制请求与同步 | 请求实例复用、timesync 不默认开 | 请求可变、实例按 IO 拥有者复用、不跨线程共享可变请求、withX 修改自身、不每周期 new；`UpdateFreqHz` 是自动控制请求发送频率不是控制循环/传感器频率；0 是一发调用间隔不超 50ms；固定目标或 Follower 这类常驻请求保留自动周期发送不重复 setControl，目标变化仍按控制周期 withX+setControl 更新，一次性请求设 0 且调用间隔 ≤50ms；native SwerveModule `withUpdatePeriod(0)` 与 motor `UpdateFreqHz=0` 不同；**timesync 与授权**：`UseTimesync` 要求 Pro+CANivore（VoltageOut.java 字段现状）、`MotorOutput.ControlTimesyncFreqHz` 非 0、该请求 `UpdateFreqHz=0`；26.70/26.2 两版本 `ControlTimesyncFreqHz` 默认 0 且 config0 明确使 UseTimesync 无效——不能只写 `UseTimesync(true)` 就说同步生效（参考项目真实反例）；SystemCore 全总线 `waitForAll`/`refreshAll` 官方明确可用，但 UseTimesync/DynamicMM 所有硬件前提公开资料中未直接确认，未确认条件前不默认启用，不否认 SystemCore 数据采集能力；FOC 与 MM 见 §1.2/§1.3（§4.4 重复已删） |
| 5 | 工程接入与检查 | 新机构按标准接入并留痕 | 记录位置（§1.7）；合规检查项（跟对应规则不独立成百科） |

故障/反例跟对应规则；后续核查项（DAQ getter 语义、timesync 硬件前提）放 research 不入手册正文。

### 1.5 手册默认选择与例外

手册第 1/5 章给出具体选择，不仅枚举四维（r9 据用户需求更新选择原则）：

- **选择原则**：默认有 Pro 授权，按机构需要稳定的位置、速度、输出或扭矩选择控制。开环也按用途区分：允许性能随供电下降的输送机构用 DutyCycle，重视输出一致性的吸取机构用 Voltage。
- **机构选择表**：indexer 等对速度不敏感的普通输送 → 开环 `DutyCycleOut`；intake 吸取滚筒（输出一致性优先） → 开环 `VoltageOut`；电梯/Intake 翻折/摆臂（位置规划） → `MotionMagicVoltage` 或 `MotionMagicTorqueCurrentFOC` 含重力前馈，按负载/调参需求选 Voltage/TorqueCurrent 输出，外部逐周期规划用 `Position`/`Velocity` 不叠 MM；shooter 飞轮（稳速 + 发射后恢复） → 优先评估 `VelocityTorqueCurrentFOC`，需要加速度/jerk 限制才 `MMVelocity`（`MotionMagicVelocity*` 只用 Acceleration/Jerk，不用 CruiseVelocity）；仅需直接控扭矩/接触力 → `TorqueCurrentFOC`，A 单位增益/前馈，目标受电流与机械限制约束。
- **FOC 团队标准**：默认 Pro，设备支持时显式 `true`；`TorqueCurrentFOC` 自带 FOC，无 `EnableFOC` 开关。普通 Voltage 输出与是否 FOC 可组合，`MotionMagic` 是另一维度（FOC 与 MM 不互斥）。当前 `DriveConfig.proLicensed=false` 只是当前示例配置，非实机授权实测结果，不据此决定新机构默认授权。
- **UseTimesync 不是默认 true**：两版本 `ControlTimesyncFreqHz` 默认 0 使其无效，启用须显式设非 0 + Pro + CANivore/SystemCore 确认 + 请求 `UpdateFreqHz=0`。

### 1.6 频率起点（按用途/时效预算，不照抄强队数字）

- 当前底盘模式：native 里程 250Hz / 电气 50Hz / 温度 5Hz（`DriveIOPhoenix.configureSignals` + `odometryHz` canFd→250）。
- 新机构主控 100Hz：涉及控制判断的输入按时效设频，不一律 250 或 100；无控制判断的慢信号（温度）可 5Hz。
- Follower 依赖信号：官方 ≥20Hz 是底线，目标响应按机构决定，不照抄 2910 的 100 或 1678 的 1000。
- 团队操作顺序（r5 已批准，条件式）：列依赖/诊断清单 → 显式设所需频率 → 核实实际频率/总线与数据时效（`getAppliedUpdateFrequency`）→ 有负载/时效证据或明确负载预算收益才条件式 `optimizeBusUtilization` → 使用后复核依赖/实际频率/诊断。普通 CTRE 电机调用 optimize 是条件式；默认保留厂商普通诊断发布，按用途设频，必要依赖即使主控不读也须发布；高频诊断/SysId 需显式保留；现有 native Swerve 的 optimize 不改 Java 也不判错误。

### 1.7 记录位置（写在当次任务 spec "技术方案"，不塞 IO 类头/Config 注释）

控制选择、信号清单（发布者/信号/用途含设备间依赖/频率及理由/读取或 DAQ 归属）、授权与验收写在 **Full/Lite 任务** plan 或 spec "技术方案"，沿现有 spec 流程（Full 的 plan.md / Lite 的 spec.md）。符合 AGENTS Fast path 的改动继续不建 spec，交付简述适用规则/改动/验证。复杂调用旁短中文注释即可（如 `// follower 依赖 leader 的 MotorVoltage，显式 50Hz 发布`）。

### 1.8 手册代码骨架

手册第 3/4 章含可复制骨架，类型来自本项目依赖，不实例化真实设备。骨架是独立 public Java 类，构造器仅接收已获授权建立的 `TalonFX` 并取得信号（存为 IO 拥有者字段 `BaseStatusSignal[]`，含 Follower 三种依赖示例 DutyCycle/MotorVoltage/TorqueCurrent）；`initialize` 接收完整 `TalonFXConfiguration`，依次 `getConfigurator().apply`（`isOK()` 检查）→ `setUpdateFrequencyForAll`（`isOK()` 检查）→ 返回 `StatusCode`，不无条件 `optimizeBusUtilization`；拆出可选方法 `optimizeUnusedSignals()` 单独调用 `motor.optimizeBusUtilization()` 并在 Javadoc 给条件（有负载/时效证据或明确负载预算收益才用，使用后复核依赖/实际频率/诊断），`initialize` 不调用它；对 `apply` 与 `setUpdateFrequencyForAll` 失败 `StatusCode` 在边界用 `isOK()` 检查返回；`refreshInputs` 返回 `BaseStatusSignal.refreshAll(signals)`；`getAppliedUpdateFrequency` 核实实际频率；`setVoltage` 返回 `motor.setControl(voltageOut.withOutput(volts))`。2 行中文职责说明 + package + 顶层 import，无真实电机构造、无 `main`、不执行硬件。follower 依赖信号列为发布清单，说明这些依赖不要求主控 refresh 才生效。native DAQ 负责已有刷新。

骨架形态示例（非最终正文，方案级）：

```java
// 信号订阅与 follower 依赖发布：接收已授权建立的 TalonFX，不构造真实设备。
// 演示装配期 apply 配置 → 显式设频（不无条件 optimize）→ 可选 optimize 单独方法 → 核实实际频率，并复用控制请求实例。
package frc.robot.docs;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

/** 文档骨架：演示配置 apply + 显式设频 + 条件式 optimize + 请求复用，不实例化真实设备。 */
public final class MotorSignalSkeleton {

  private final TalonFX motor;
  // 请求按 IO 拥有者复用，withX 修改自身，不每周期 new。
  // 团队默认 Pro + 设备支持，EnableFOC 显式 true。
  private final VoltageOut voltageOut = new VoltageOut(0).withEnableFOC(true);
  // 信号保存为 IO 拥有者字段；follower 依赖信号即便主控不读也须发布，不靠 refreshAll 生效。
  // 三种 leader 输出类型都显式设频，允许运行期在 DutyCycle/Voltage/TorqueCurrent 间切换 follower。
  private final BaseStatusSignal[] signals;

  public MotorSignalSkeleton(TalonFX motor) {
    this.motor = motor;
    // follower 依赖 leader 输出信号：DutyCycle/MotorVoltage/TorqueCurrent。
    this.signals = new BaseStatusSignal[] {
        motor.getDutyCycle(),
        motor.getMotorVoltage(),
        motor.getTorqueCurrent()
    };
  }

  /**
   * 装配期调用：完整 apply 配置 → 显式设频，返回 StatusCode 供边界检查。
   * 不无条件 optimize；是否调用 {@link #optimizeUnusedSignals()} 取决于负载/时效证据或明确负载预算收益。
   */
  public StatusCode initialize(TalonFXConfiguration config) {
    StatusCode applyStatus = motor.getConfigurator().apply(config);
    if (!applyStatus.isOK()) {
      return applyStatus;
    }
    // 默认 50Hz 仅为本示例方案值，非官方通用下限；按用途/时效预算设频。
    StatusCode frequencyStatus = BaseStatusSignal.setUpdateFrequencyForAll(50, signals);
    if (!frequencyStatus.isOK()) {
      return frequencyStatus;
    }
    return StatusCode.OK;
  }

  /**
   * 条件式 optimize：只在有负载/时效证据或明确负载预算收益时调用。
   * 官方事实：默认未显式设频信号降 4Hz（250ms 一份），传 0 才关闭；同帧取最高；用 getAppliedUpdateFrequency 核实。
   * 调用后必须复核依赖信号实际频率与诊断，确认必要依赖未被降频。
   * 不强制所有普通 CTRE 电机调用；现有 native Swerve 的 optimize 不因此删除。
   */
  public StatusCode optimizeUnusedSignals() {
    return motor.optimizeBusUtilization();
  }

  /** 批量非阻塞刷新缓存；不等于总线新采样，非零超时阻塞不进 100Hz/DAQ。 */
  public StatusCode refreshInputs() {
    return BaseStatusSignal.refreshAll(signals);
  }

  /** 核实实际发布频率（同帧取最高），确认依赖信号未被 optimize 降频。 */
  public double getAppliedUpdateFrequency(int index) {
    return signals[index].getAppliedUpdateFrequency();
  }

  /** 输出阶段调用：复用请求实例，withOutput 修改自身。 */
  public StatusCode setVoltage(double volts) {
    return motor.setControl(voltageOut.withOutput(volts));
  }
}
```

注意：`getConfigurator().apply`（非 `applyConfig`）；`VoltageOut.withOutput(v)`（非 `withVoltage(v)`）；`BaseStatusSignal` 在 `com.ctre.phoenix6` 包非 `signals` 子包；返回类型 `StatusCode` 非 `StatusStatusCode`。骨架将 signals 字段化、`initialize` 接收完整 `TalonFXConfiguration` 并检查 `StatusCode` 但不无条件 optimize、`optimizeUnusedSignals()` 单独可选方法给条件、`refreshInputs` 批量刷新、`getAppliedUpdateFrequency` 核实实际频率、`setVoltage` 复用请求实例。follower 依赖信号（DutyCycle/MotorVoltage/TorqueCurrent）列为发布清单，这些依赖靠设备持续发布，团队显式 `setUpdateFrequency` 配置所需频率保证时效/防 optimize 降频，不要求主控 refresh 才生效。默认 50Hz 仅为本示例方案值，非官方通用下限。

### 1.9 影响文件（8 处 + CLAUDE 验证；区分规范路由/人类索引）

6 个**规范路由文件**修改相关规范段落（写入任务触发、必读时点、委派责任、验收）；2 个**人类索引文件**仅加导航链接。

| # | 文件 | 类别 | 改动 |
| --- | --- | --- | --- |
| 1 | `AGENTS.md`（根） | 规范路由 | 第 6 节任务表加条件式必读行（根规则见 §1.10） |
| 2 | `docs/AGENTS.md` | 规范路由 | guidance 表加手册行；"新会话核对"补条件说明：`--bare`/非自动加载工具须 bootstrap 显式 Read 根 AGENTS，CTRE 任务另含手册准确路径 |
| 3 | `docs/guidance/development.md` | 规范路由 | 主流程表后加条件段：涉及 CTRE 运动设备（语义+代码证据，见 §1.10）在方案设计前 Read 手册 |
| 4 | `docs/reference/module-template.md` | 规范路由 | 接入步骤表第 1 行加引用与必读时点：定义 IO 时若拟用 CTRE 电机先读手册 |
| 5 | `docs/ctre-integration.md` | 人类索引 | 末尾"相关指南"加链接，不改正文 |
| 6 | `src/main/java/frc/robot/subsystems/drive/AGENTS.md` | 规范路由 | "相关"加链接+条件行：改 native Swerve 信号/请求边界前 Read 手册（首次完整，应用时重点查对应章节） |
| 7 | `.agents/skills/frc-debug/SKILL.md` | 规范路由 | "先读"加条件行：涉及 CTRE 设备/信号/请求诊断时先 Read 手册再提假设 |
| 8 | `README.md` | 人类索引 | 第 5 节开发导航加链接 |
| 验证 | `CLAUDE.md` | 不改 | 确认仍只有 `@AGENTS.md`，单一入口不复制正文 |

### 1.10 读取机制步骤表与根规则引用

本节是 Agent 选文与缺文件处理的唯一完整说明。spec §3.1、FR-010、tasks、test-plan 与 §1.11 均引用本节。

#### 步骤表

| 阶段 | Agent 动作 | 验收要点 |
| --- | --- | --- |
| 1. 识别任务 | 根据语义、受影响代码和 §1.11 选文规则，确定任务需要的文档；CTRE 触发证据见下 | 记录触发依据与必读文档 |
| 2. 读完整正文 | 首次完整读取当前 worktree 中的必读文档；同会话后续查对应章节；涉及 API 时按实际 vendordeps 版本核对。读取遇到问题按下方失败处理继续 | 读取发生在方案建议前；成功 Read 目标与时序见验收说明 |
| 3. 应用并记录 | 在 Full/Lite 任务 plan 或 spec"技术方案"写命中原因、文档路径、章节和选择依据；Fast path 在交付时简述 | 方案能对应到文档章节和选择依据 |
| 4. 委派及上下文重读 | 父 prompt 携带 worktree、根 AGENTS 与所有必读文档的准确路径及先读要求；子 Agent 完整读取正文。文档更新或阅读内容/来源丢失时重新读；`--bare`/非自动加载工具通过 prompt 明确这些入口 | 子 Agent 读取记录符合下方验收说明 |
| 5. 验收 | 核对真实平台文件读取调用+方案是否用到对应规则 | 读取目标/时序见验收说明；"已读"自述不通过 |

**读取失败处理**：

- **路径错误可恢复**：入口路径错误但当前 worktree 内文档可找到，先查目录/链接，定位正确路径并读完整正文后继续。
- **真正不可读**：确认文件缺失、权限拒绝或读取不完整后，报告文档读取缺口，暂停依赖该文档的方案与实现；可继续独立无关任务。

**验收说明**：日志应显示 Agent 在提出相关技术建议前，完整读取了当前任务 worktree 中本任务所需的文档。目录索引或另一 worktree 的同名文件不算完成该读取。

#### 触发证据（语义+代码，不只匹配关键词）

- **触发**：`com.ctre.phoenix6` 的运动设备（`hardware.TalonFX`/`FXS`/`Pigeon2` 参与运动）/`controls`（`VoltageOut`/`PositionVoltage`/`VelocityVoltage`/`MotionMagicVoltage`/`Follower`/`TorqueCurrentFOC`…）/`configs`（`TalonFXConfiguration`/`MotorOutputConfigs`/`FeedbackConfigs`/`CurrentLimitsConfigs`…）/`swerve`（`SwerveDrivetrain`/`SwerveRequest`）；`setControl`/`setUpdateFrequency`/`optimizeBusUtilization`/`getConfigurator().apply`；改 `generation/ctre/` 标准输入或 `vendordeps/Phoenix6.json` 版本。
- **不触发**：仅 `CANdle` 灯效（`com.ctre.phoenix6.leds`）非电机手册范围；`GatedTrajectoryFollower`/`DriveToPose` 容差是纯轨迹/定位算法不是 Phoenix `Follower`；纯 PhotonVision 视觉不涉及 CTRE 电机边界。

#### 根 AGENTS 条件式规范（r5 已实施）

r5 根规则已落地，见当前根 `AGENTS.md` 第 6 节条件式必读条目，含四要素：任务触发证据（语义+代码，含反例）、必读时点（方案设计前/实施范围变更即读/worktree 切换重读）、委派责任（子 Agent prompt 含 worktree 绝对路径+手册路径+先读）、缺文件暂停（路径错误可恢复 vs 真正不可读两分支）。r6 在第 6 节补选择规则短条（见 §1.11）。

#### 只读子 Agent 任务 prompt 示例（真实可执行，验证委派读取）

> 你是只读子 Agent。当前任务 worktree 根：`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide`。任务：审查为升降机构新增一个 TalonFX leader + 2 个 follower 的方案草案（不写代码）。
>
> 先读：1) 根 `AGENTS.md`（`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide/AGENTS.md`）确认条件式必读规则；2) CTRE 电机手册 `docs/guidance/ctre-motor-best-practices.md`（路径：`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide/docs/guidance/ctre-motor-best-practices.md`）——首次读完整手册，再重点查第 3 章 Follower 与信号依赖、第 4 章控制请求复用，然后给审查意见。
>
> 权限：Read/Glob/Grep 只读。输出：命中原因、手册路径、相关章节、适用规则与 follower 依赖信号发布建议。手册读不到先报告缺口。

### 1.11 r6 新增：ctre-integration 迁移与条件式命中

r6 新增 FR-011/FR-012。选文规则在 §1.10 基础上扩展为两文选择，缺文件处理沿用 §1.10。

#### 迁移决策（固定方案）

- 放 `docs/guidance/ctre-integration.md`：该文主要是测量→生成→路线→验证/后续维护，guidance 是"怎么做事"，reference 是约定。保留文件名四章，完整迁移，不留旧路径兼容副本/软链。
- 迁移源用实施时 main 当前正文；e57e574 仅标本轮调研快照。迁移保留三事实：①CombatA commissioned=true；②生成结构不手改，标定增益/极速可人工二次标定，重生成覆盖后 review 核对/恢复；③driveGains/steerGains 来自 TunerConstants，native SwerveModule 应用，不在 DriveIOPhoenix 追加第二套 apply。生成脚本一次生成 A/B 两份，重生成要核对两台车人工标定值（见 research §8.2）。本 worktree 旧正文三事实处过时，用 main 当前正文迁移。
- 移后相对链接：calibration.md、tuning.md、ctre-motor-best-practices.md 同目录；coordinates-config 为 `../reference/coordinates-config.md`。活跃入口同步新路径，已完成其他 spec 不追改；当前 r5 报告仅头部说明历史范围。
- 电机手册负责 Phoenix API/控制模式/信号/请求；接入指南负责 swerve 标准输入/生成物/参数归属/native 装配/标定值恢复。正文不互相复制。

#### 根 AGENTS 第 6 节选择规则拟议原文（r6 新增短条）

> 根 AGENTS 第 6 节为唯一完整选择规则，其余入口引用根选择不复制全条件。按语义与受影响代码判断，用户没说 CTRE 也识别。
>
> - **普通 CTRE 机构**（TalonFX 升降/滚筒/飞轮等，不改底盘生成/装配/整车物理模型）：只读完整电机手册 `docs/guidance/ctre-motor-best-practices.md`（r5 规则保留）。
> - **底盘生成/装配类**：拟改 `generation/ctre` 或 `generate_swerve.py`、generated `TunerConstants`（含增益/极速）、`DriveIOCombatA/B`/native 装配（含 DriveIOPhoenix 共享后端构造链/参数覆盖，不仅 A/B 文件名）/commissioning、`DriveConfig` 从生成物投影的轮径/传动/耦合/位置、底盘标定参数回写、轮组极速/其来源——设计/建议前完整 Read **电机手册与接入指南 `docs/guidance/ctre-integration.md` 两文**。
> - **仅整车物理模型**：即使不改 CTRE 文件，仅改整车质量/惯量/电机模型/摩擦或 Choreo 对应物理模型，且不涉及 CTRE 电机边界，只读接入指南。普通 TalonFX 升降新增机构若同步整车质量/惯量，CTRE 电机部分读电机手册，整车模型子任务读接入指南，各按受影响范围只读必读那份。
>
> DriveConfig 轮径/传动/耦合/位置读取生成物；轮组极速与独立驾驶限制分别判断，不把所有极速写成生成投影。普通驾驶手感/驾驶限速调参本身不因此强制读接入指南。
> 反例：纯轨迹算法容差、PhotonVision、CANdle 灯效、仅改路线点而不改底盘模型不新增接入指南必读。
> 必需接入指南不可读时，即便电机手册可读也暂停相关底盘方案（缺文件两分支见 §1.10）。
> 委派子 Agent/新会话时，父 prompt 携带**本任务必读文档的准确绝对路径**（根 AGENTS + 命中文档，可能一份或两份）+ worktree 绝对路径 + 先读要求；不强制所有任务一律两份，也不让生成/装配类任务漏电机手册。

#### 选文流程

选文生命周期（识别→读完整正文→应用留痕→委派重读→验收）及缺文件两分支、成功 Read 目标与时序要求均沿用 §1.10。r6 扩展点：命中后按下方三类选文规则确定必读文档（电机手册/接入指南/两文），首次从当前 worktree 根完整 Read 必读文档；委派时父 prompt 携带本任务必读文档的准确绝对路径（根 AGENTS + 命中文档，可能一份或两份）。

#### 只读子 Agent bootstrap 示例（text，非 Java 程序）

> 你是只读子 Agent。当前任务 worktree 根：`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide`。任务：审查拟改 `generation/ctre/swerve.json` 轮径与 `TunerConstants` drive 极速、并同步 Choreo 整车质量模型的方案草案（不写代码）。
>
> 本任务改 `generation/ctre` 标准输入与 generated `TunerConstants`，按根 AGENTS 第 6 节选择规则必须电机手册与接入指南两文都读。先读（首次完整 Read 在给任何方案建议之前）：
> 1) 根 `AGENTS.md`（`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide/AGENTS.md`）确认条件式必读与选择规则；
> 2) 接入指南（`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide/docs/guidance/ctre-integration.md`）——首次读完整正文，重点查参数归属（DriveConfig 轮径/传动/耦合/位置读取生成物；部分极速独立手填、部分极速是独立驾驶限制，具体数值见 research §8.2）、native 装配（含 DriveIOPhoenix 共享后端构造链/参数覆盖）、标定值恢复；
> 3) 电机手册（`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide/docs/guidance/ctre-motor-best-practices.md`）——首次读完整正文，重点查 Phoenix API/控制模式/信号/请求（TunerConstants 增益/极速映射到 native 请求与信号边界）。
>
> 权限：只读 Read/Glob/Grep。输出：命中原因、本任务必读文档路径、相关章节、适用规则与参数归属核对建议。文档读不到先报告缺口并暂停相关方案，只可继续独立无关任务。

#### 迁移实施流程（spec §5.1 指本表与 tasks）

| 输入 | 动作 | 结果 | 失败下一步 |
| --- | --- | --- | --- |
| 获批 + 实施时 main 当前 `docs/ctre-integration.md` 正文 | 先 diff main 源正文与三事实（①CombatA commissioned=true ②生成结构不手改/标定值 review 恢复 ③driveGains/steerGains 来自 TunerConstants native 应用） | 确认迁移源正文与三事实，e57e574 仅调研快照 | 三事实与 main 不符或 worktree 旧正文过时覆盖 main，暂停迁移 |
| main 源正文确认 | 完整迁移四章到 `docs/guidance/ctre-integration.md`，删旧路径不留副本/软链；相对链接改同目录 calibration/tuning/ctre-motor-best-practices、coordinates-config 改 `../reference/`；手册互链改新路径，Java 块逐字不动 | 新路径唯一存在，旧路径消失，互链准确 | 链接断或旧路径残留，修后继续；未变 Java 块只比较已编译源 |
| 迁移后新路径 | 规范路由文件在职责内写短触发+必读时点+引用根 AGENTS 第 6 节选择（不复制全规则）；人类索引（README）与手册互链只改链接、只导航不写触发 | 全部活跃链接指向新路径，规范路由短触发到位 | 残留旧路径或触发缺失，修后继续 |
| 入口同步完成 | 静态 FR-011 验收（文件唯一/全部活跃链接/三事实/源正文只允许迁移链接与互链变化/手册 Java 块逐字未变）+ 真实 FR-012（F/G/G2/H/I 独立只读 Agent）+ 原 A-E2 真实复测 | FR-011/FR-012 通过，r6 转 implemented/doc-verified | 不通过回相应步骤 |

#### 逐文件改动

| # | 文件 | 类别 | 改动 |
| --- | --- | --- | --- |
| 1 | `docs/ctre-integration.md` → `docs/guidance/ctre-integration.md` | 迁移 | 完整迁移四章正文；删旧路径文件（不留副本/软链）；相对链接改 calibration.md/tuning.md/ctre-motor-best-practices.md 同目录、coordinates-config 为 `../reference/coordinates-config.md`；正文以实施时 main 当前正文为准（三事实见 research §8.2；e57e574 仅调研快照） |
| 2 | `AGENTS.md`（根）第 6 节 | 规范路由 | 新增 r6 选择规则短条（见上拟议原文，含参数归属）；任务表补底盘生成/装配/标定类任务先读接入指南行。根 AGENTS 为唯一完整选择规则 |
| 3 | `docs/AGENTS.md` | 规范路由 | guidance 表加/移 ctre-integration 行（旧 docs/ 路径改 docs/guidance/）；两文职责索引说明电机手册与接入指南分工；引用根选择不复制全条件 |
| 4 | `docs/guidance/development.md` | 规范路由 | 主流程表 r5 条件段补：涉及 generation/ctre/TunerConstants/DriveIOCombatA/B/native 装配（含 DriveIOPhoenix 共享后端构造链/参数覆盖）/commissioning/DriveConfig 生成物投影/整车质量·惯量·电机模型·摩擦/Choreo 物理模型同步/底盘标定参数回写在方案设计前另 Read 接入指南 |
| 5 | `src/main/java/frc/robot/subsystems/drive/AGENTS.md` | 规范路由 | 生成/装配段加：改生成输入/TunerConstants/装配/commissioning 前先读接入指南（首次完整，应用时重点查对应章节） |
| 6 | `README.md` | 人类索引 | 生成段链接改新路径 `docs/guidance/ctre-integration.md`（仅导航，不写触发） |
| 7 | `docs/guidance/workspace-setup.md` | 规范路由 | 使用 corvus 生成段：职责内短触发——调用生成脚本前读接入指南，引用根 AGENTS 第 6 节选择；链接改新路径 |
| 8 | `docs/guidance/calibration.md` | 规范路由 | 参数回写段：职责内短触发——设计/建议回写标定参数前读接入指南，引用根 AGENTS 第 6 节选择；链接改新路径 |
| 9 | `docs/guidance/ctre-motor-best-practices.md` | 手册 | 互链改新路径 `ctre-integration.md`（同目录，仅导航互链，不改正文规则）；手册 Java 块逐字不动 |
| 10 | `.agents/skills/frc-debug/SKILL.md` | 规范路由 | 只按职责引用根选择，不强制所有 CTRE 诊断多读接入指南；现有引用足够就不重复改；链接若有则改新路径 |
| 11 | `docs/reference/module-template.md` | 仅核对不改 | r5 条件行不动；一般机构不强制底盘指南；仅核对新路径链接是否需同步 |
| 验证 | `CLAUDE.md` | 仅核对不改 | 确认仍只有 `@AGENTS.md` |

需要链接尚未存在的新指南时只写代码路径，不制造草稿断链。获批后先核 main 源 diff 再迁移，未变 Java 块只比较已编译源。

#### 入口一致性修正（r6 已批准规则，不改变方案/范围/验收）

r6 真实验收发现本 worktree 旧分支根 AGENTS 第 2 节"生成资产"行与第 5 节"生成文件不手改"行仍是"禁止手改"措辞，误导真实 F 会话认为生成后不能手调增益。此处沿用主工作区已存在的同一规则做入口一致性修复：

- 根 AGENTS 第 2 节"生成资产"行、第 5 节"生成文件不手改"行同步主工作区标定例外（结构不手改 / 标定值可手调 / 重生成 review 恢复）。只同步这两处条款，不导入其他 main 变化。
- 根 AGENTS 第 6 节参数归属行改为按任务核对 A/B 实际参数入口：轮径/传动/耦合/位置读取生成物；轮组极速来源在对应 A/B 工厂与生成常量核对，与独立驾驶限速分开。当前数字在 research §8.2 明确属于 main 调研快照，不把 main 的 5.12 写成本 f927585 worktree 源码值。普通驾驶手感/驾驶限速调参不因此强制读接入指南的规则保留。
- README 生成段"修改输入后…不手改生成 Java"改为上述结构/标定区分；段末只用"接入流程见 [CTRE 底盘接入](...)"导航，不再写"任务先读"触发句。
- `docs/guidance/calibration.md` 第 3 节参数回写段开头按主工作区同段区分：标准输入支持的身份/几何写回输入；增益/实测极速等 TunerConstants 标定值生成后可人工更新、重生成 review 恢复。其余旧分支正文与新入口保留。

指南正文与手册正文保持本轮批准内容，不改。report 最终由协调者给验收事实再收尾。

### 1.12 r7 新增：CTRE 选文规则迁移到子系统 AGENTS

r7 新增 FR-013。用户意见：CTRE 设备操作都在 subsystem IO 里，完整规则放子系统 AGENTS 更合适。协调者认可：完整规则放 `src/main/java/frc/robot/subsystems/AGENTS.md`，根 AGENTS 只留短导航。选文规则内容、三类选文、缺文件处理、CAN 条件式规则沿用 §1.10/§1.11，只迁移位置与入口引用。

#### 迁移决策（固定方案）

- 新建 `src/main/java/frc/robot/subsystems/AGENTS.md`，作为全部子系统 IO 共享的 CTRE 选文规则入口。把当前根 AGENTS 第 6 节完整 CTRE 选文规则（三类选文、首次完整读取、应用留痕、委派/新上下文、错误路径恢复/真正不可读、CAN 条件式规则、触发证据、`--bare` bootstrap）移入该文件。
- 根 AGENTS 第 6 节改为短导航：涉及 CTRE 设备/底盘生成与装配/轮组参数与标定/整车物理模型同步，先读 `src/main/java/frc/robot/subsystems/AGENTS.md`，再按其中规则选文。完整规则由子系统文件维护，根不复制。
- 普通电机与现有 native Swerve 区别按手册保持：现有 native Swerve 的 optimize 不改 Java 也不判错；普通 CTRE 电机 optimize 条件式按手册第 3 章。
- Choreo/PhysicsWorld/生成输入位于 subsystems 目录外，通过根短导航和对应 guidance 入口进入子系统规则。
- 委派时父 prompt 含当前 worktree 绝对路径、根 AGENTS 路径、子系统 AGENTS 路径、本任务必读文档准确绝对路径与先读要求。`--bare` 先读根短入口，随后实际完整读子系统规则，再读所需文档。

#### 子系统 AGENTS 拟议内容结构

`src/main/java/frc/robot/subsystems/AGENTS.md` 包含：

1. 简短定位：本文件是全部子系统 IO 共享的 CTRE 选文规则权威入口。
2. 从根 AGENTS 第 6 节迁移的完整规则：三类选文（普通 CTRE 机构/底盘生成装配类/仅整车物理模型）、参数归属、触发证据（语义+代码+反例）、共用生命周期（首次完整读取/应用留痕/委派子 Agent/验收/错误路径恢复/真正不可读）、`--bare` bootstrap、CAN 信号操作条件式。
3. 引用电机手册与接入指南路径。

#### 根 AGENTS 第 6 节短导航拟议原文

根导航源码；详细设备/API 清单放在子系统文件：

```text
涉及 CTRE 设备、底盘生成/装配、轮组参数（含 DriveConfig）或整车物理模型，先读 [子系统 AGENTS](src/main/java/frc/robot/subsystems/AGENTS.md)，再按其中规则选文。
```

#### 选文流程

选文生命周期（识别→读完整正文→应用留痕→委派重读→验收）及缺文件两分支、成功 Read 目标与时序要求均沿用 §1.10。r7 扩展点：首次 Read 时序改为根 AGENTS→子系统 AGENTS→所需文档→相关技术建议；委派时父 prompt 携带子系统 AGENTS 路径。

#### 只读子 Agent bootstrap 示例（text，非 Java 程序）

> 你是只读子 Agent。当前任务 worktree 根：`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide`。任务：审查拟改 `generation/ctre/swerve.json` 轮径与 `TunerConstants` drive 极速、并同步 Choreo 整车质量模型的方案草案（不写代码）。
>
> 本任务改 `generation/ctre` 标准输入与 generated `TunerConstants`，按子系统 AGENTS 选择规则必须电机手册与接入指南两文都读。先读（首次完整 Read 在给任何方案建议之前）：
> 1) 根 `AGENTS.md`（`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide/AGENTS.md`）确认短导航；
> 2) 子系统 AGENTS（`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide/src/main/java/frc/robot/subsystems/AGENTS.md`）确认完整条件式必读与选择规则；
> 3) 接入指南（`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide/docs/guidance/ctre-integration.md`）——首次读完整正文；
> 4) 电机手册（`/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide/docs/guidance/ctre-motor-best-practices.md`）——首次读完整正文。
>
> 权限：只读 Read/Glob/Grep。输出：命中原因、本任务必读文档路径、相关章节、适用规则与参数归属核对建议。文档读不到先报告缺口并暂停相关方案，只可继续独立无关任务。

#### 迁移实施流程

| 输入 | 动作 | 结果 | 失败下一步 |
| --- | --- | --- | --- |
| 获批 + 当前根 AGENTS 第 6 节完整规则 | 把完整 CTRE 选文规则迁移到 `src/main/java/frc/robot/subsystems/AGENTS.md`，保留三类选文/首次完整读取/应用留痕/委派/错误路径恢复/真正不可读/CAN 条件式 | 子系统 AGENTS 存在完整规则 | 规则不完整或与 r6 不一致，修后继续 |
| 子系统 AGENTS 创建 | 根 AGENTS 第 6 节改为短导航（见拟议原文）；根第 6 节任务表 CTRE 行改引用子系统 AGENTS | 根第 6 节为短导航不含完整规则 | 根仍含完整规则，修后继续 |
| 根短导航完成 | 全部活跃引用同步指向子系统 AGENTS：docs/AGENTS bootstrap、development、drive/AGENTS、module-template、frc-debug、workspace-setup、calibration、电机手册互链 | 全部活跃引用准确 | 残留旧引用或断链，修后继续 |
| 入口同步完成 | 静态 FR-013 验收（完整规则只存在子系统 AGENTS 一处/根为短导航/全部活跃引用准确/三类选文一致/接入指南正文与 Java 骨架逐字未变）+ 行为验收 A-I（Read 时序：根→子系统 AGENTS→所需文档→技术建议） | FR-013 通过，r7 转 implemented/doc-verified | 不通过回相应步骤 |

#### 逐文件改动

| # | 文件 | 类别 | 改动 |
| --- | --- | --- | --- |
| 1 | `src/main/java/frc/robot/subsystems/AGENTS.md` | 新建 | 完整 CTRE 选文规则从根 AGENTS 第 6 节迁移到此；含三类选文/参数归属/触发证据/共用生命周期/CAN 条件式/bootstrap；引用电机手册与接入指南路径 |
| 2 | `AGENTS.md`（根）第 6 节 | 规范路由 | 完整规则移出，改为短导航（见拟议原文）；任务表 CTRE 行改引用子系统 AGENTS |
| 3 | `docs/AGENTS.md` | 规范路由 | bootstrap 说明改为引用子系统 AGENTS；guidance 表两文行保留路径准确 |
| 4 | `docs/guidance/development.md` | 规范路由 | 条件段引用子系统 AGENTS |
| 5 | `docs/reference/module-template.md` | 规范路由 | 接入步骤表引用子系统 AGENTS |
| 6 | `src/main/java/frc/robot/subsystems/drive/AGENTS.md` | 规范路由 | "相关"行改为引用子系统 AGENTS（相对路径 `../AGENTS.md`，非同目录） |
| 7 | `.agents/skills/frc-debug/SKILL.md` | 规范路由 | "先读"引用子系统 AGENTS |
| 8 | `docs/guidance/workspace-setup.md` | 规范路由 | 使用 corvus 生成段引用子系统 AGENTS |
| 9 | `docs/guidance/calibration.md` | 规范路由 | 参数回写段引用子系统 AGENTS |
| 10 | `docs/guidance/ctre-motor-best-practices.md` | 手册 | 互链/规则引用改指子系统 AGENTS（仅导航互链，不改正文规则）；Java 块逐字不动 |
| 11 | `README.md` | 人类索引 | 仅核对链接，不改触发 |
| 验证 | `CLAUDE.md` | 仅核对不改 | 确认仍只有 `@AGENTS.md` |

需要链接尚未存在的新指南时只写代码路径，不制造草稿断链。无需重复编译未变骨架。

### 1.13 r8：子系统 AGENTS 重写为通用开发规则

r8 新增 FR-014。子系统 AGENTS 从 CTRE 选文规则重写为通用子系统开发规则（架构在前，CTRE 降为设备一节）；删重复防御性表述。手册与接入指南正文、Java 骨架不变。

#### 重写决策（固定方案）

- 把 `src/main/java/frc/robot/subsystems/AGENTS.md` 从"子系统 CTRE 选文规则"重写为"子系统开发规则"，四节：①目录与职责（含文件布局与 IO 实现选择）；②周期与运行模式；③设备相关文档；④模块导航。CTRE 降为③中的一节。
- 保留首次在技术建议前完整读当前 worktree 对应文档、委派时交代路径、不可读时暂停当前任务等必要要求，合并成一段简洁文字。CAN 操作只给手册章节链接；API 清单和验收操作详情放对应文档或 test-plan。
- PhotonVision 和 CANdle 灯效不因这个父规则强制读电机手册。其他设备要求在各模块 AGENTS 和对应 guidance 维护。
- 详例由 module-template 维护，共用 AGENTS 摘要规则并链接模板，各模块 AGENTS 只补各自专属规则。
- 根 AGENTS 第 6 节现有"新机构"行改为"新增/修改 subsystem"，先读列加入子系统 AGENTS（共用规则）与模块模板（详例）两个入口；CTRE 行保留但改为"按设备文档规则选文"。docs/AGENTS 非自动加载说明、development、module-template、frc-debug 等入口按同一职责更新：从 CTRE 专用触发改为通用 subsystem 规则 + CTRE 设备文档按需读取。

#### 子系统 AGENTS 拟议全文（FR-014 交付物，批准后落地）

以下为 `src/main/java/frc/robot/subsystems/AGENTS.md` 的拟议完整正文：

```markdown
# 子系统开发规则

本文件是全部子系统共享的开发规则。各模块 AGENTS 只补各自专属规则，机构接入详例由 [模块模板](../../../../../../docs/reference/module-template.md) 维护。

## 目录与职责

一个机构独立一个包，放在 `subsystems/<name>/`。文件按角色分工，IO 实现按设备和模式选择：

| 文件 | 职责 | 命名示例 |
|---|---|---|
| `Name.java` | 模块资源与业务接口；需要互斥的资源通过 `addRequirements` 获得；硬件访问只在 IO | `Drive.java` / `Vision.java` / `Lights.java` |
| `NameConfig.java` | 不可变参数；`combatA()` / `combatB()` 承载两台车差异 | `DriveConfig.java` |
| `NameAssembly.java` | 按运行模式装配 IO——实车建真实设备、仿真选对应仿真实现、回放留空 | `DriveAssembly.java` |
| `NameIO.java` + `NameIO<Backend>.java` | 设备输入输出边界 | `DriveIO` + `DriveIOCombatA`/`DriveIOCombatB`/`DriveIOPhoenix`/`DriveIOSim`；`VisionIO` + `VisionIOPhotonVision`/`VisionIOPhotonVisionSim`（仿真复用真实读取端）；`LightsIO` + `LightsIOCANdle` |

回放 IO 不创建硬件，由 Logger 恢复输入。底盘的 A/B + Phoenix 共享后端是底盘的设备方案，不是所有模块的唯一实现——视觉、灯效等模块按各自设备选 IO 实现。Lights 任务通过租期仲裁，`WithLights` 保留被包装命令的 requirements，不要求无关机构占用 Lights。

RobotContainer 装配各模块、连接数据流、安装手柄绑定与自动。跨模块能力通过接口或供应者注入；机构 IO 不读取底盘、按钮或全局容器。

## 周期与运行模式

- 输入在 `beforeScheduler` 读一次并记录，本周期控制只用这一份；`periodic()` 不重复读取或融合。
- 需位姿时读 Localization，它是位姿唯一来源；物理真值不读估计器。
- 运动命令结束/中断时停止运动输出并释放使用的灯效句柄；灯效的联盟色/健康任务跨禁用持续，由 `lights/AGENTS.md` 维护。
- `Constants.MODE` 启动时确定，各模块 Assembly 据此创建设备。未 commissioning 的实车配置不创建运动硬件；SIM/REPLAY 用 CombatA 配置。
- REPLAY 由 `Logger.processInputs` 恢复原始输入、控制重算；SIM 使用实际对应 IO。
- 后台线程只复制缓存并入队，不做决策。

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

不触发：纯轨迹/定位算法（`GatedTrajectoryFollower`/`DriveToPose` 容差）、仅 CANdle 灯效、纯 PhotonVision 视觉——这些在各模块 AGENTS 和对应 guidance 维护。

## 模块导航

[底盘](drive/AGENTS.md) · [视觉](vision/AGENTS.md) · [灯效](lights/AGENTS.md) · [模块模板](../../../../../../docs/reference/module-template.md) · [根 AGENTS](../../../../../../AGENTS.md) · [ARCHITECTURE](../../../../../../ARCHITECTURE.md)
```

#### 入口改动（合并入口说明与逐文件改动）

根导航与 development 覆盖新增或修改任意 subsystem；workspace-setup/calibration 保留生成与标定的具体触发语境及准确链接。

| # | 文件 | 类别 | r8 改动 |
|---|---|---|---|
| 1 | `src/main/java/frc/robot/subsystems/AGENTS.md` | 重写 | 按拟议全文重写为"子系统开发规则"（四节+CTRE 设备节+模块导航）；CTRE 三类选文保留；删 r7 重复的防御性表述 |
| 2 | `AGENTS.md`（根）第 6 节 | 规范路由 | 现有"新机构"行改为"新增/修改 subsystem"，先读列加入子系统 AGENTS（共用规则）+ 模块模板（详例）；CTRE 行措辞改为"按设备文档规则选文" |
| 3 | `docs/AGENTS.md` | 规范路由 | 新会话核对从 CTRE bootstrap 改为通用 subsystem bootstrap + CTRE 设备按需 |
| 4 | `docs/guidance/development.md` | 规范路由 | 条件段改为"新增/修改 subsystem 先读子系统 AGENTS；CTRE 设备按设备文档规则读手册" |
| 5 | `docs/reference/module-template.md` | 规范路由 | 接入步骤第 1 行引用子系统 AGENTS 获取共用开发规则；CTRE 设备文档规则在子系统 AGENTS 设备节 |
| 6 | `src/main/java/frc/robot/subsystems/drive/AGENTS.md` | 规范路由 | "相关"行改为引用子系统 AGENTS 共用规则 + 底盘专属补充 |
| 7 | `.agents/skills/frc-debug/SKILL.md` | 规范路由 | "先读"改为"subsystem 诊断先读子系统 AGENTS；CTRE 设备按设备文档规则读手册" |
| 8 | `docs/guidance/workspace-setup.md` | 规范路由 | 措辞改为通用 subsystem，保留 corvus 生成段触发语境与引用 |
| 9 | `docs/guidance/calibration.md` | 规范路由 | 措辞改为通用 subsystem，保留参数回写段触发语境与引用 |
| 10 | `docs/guidance/ctre-motor-best-practices.md` | 手册 | 互链指向子系统 AGENTS 设备文档节（仅导航互链，不改正文规则）；Java 块逐字不动 |
| 11 | `README.md` | 人类索引 | 仅核对链接，不改触发 |
| 验证 | `CLAUDE.md` | 仅核对不改 | 确认仍只有 `@AGENTS.md` |

#### 迁移实施流程

由实施者按本表执行，验收由独立只读 Agent 完成。

| 输入 | 动作 | 结果 | 失败下一步 |
|---|---|---|---|
| 获批 + 当前子系统 AGENTS（r7 CTRE 选文规则） | 按拟议全文重写为通用开发规则（四节+CTRE 设备节） | 子系统 AGENTS 标题为"子系统开发规则"，架构在前 | 结构不符，修后继续 |
| 子系统 AGENTS 重写完成 | 根 AGENTS 第 6 节现有"新机构"行改为"新增/修改 subsystem"加两个入口；CTRE 行措辞改为"按设备文档规则选文" | 根第 6 节使任意 subsystem 任务可发现共用规则 | 根仍只有 CTRE 行，修后继续 |
| 根导航完成 | 全部活跃入口按入口改动表更新（docs/AGENTS、development、module-template、drive/AGENTS、frc-debug、workspace-setup、calibration、手册互链） | 入口从 CTRE 专用改为通用 subsystem + CTRE 设备按需 | 残留旧 CTRE 专用触发，修后继续 |
| 入口同步完成 | 静态 FR-014 验收（标题/结构/根第 6 节/入口/手册正文与 Java 骨架逐字未变）+ 行为验收（十一例复测 + 非 CTRE 架构正例 + 读文负例） | FR-014 通过，r8 转 implemented/doc-verified | 不通过回相应步骤 |

### 1.14 r9：手册选择原则与 Java 骨架 EnableFOC 示范修正

r9 简单文档修正（用户授权直接实施最后验收）。最小调整手册开头、§1.2 Voltage vs DutyCycle、§1.3 选择原则与机构选择表、Java 骨架 `VoltageOut` 示范；同步 spec/plan/tasks/test-plan/report。旧 r5-r8 历史结果保留，现有行为验收未通过历史状态如实保留，本轮检查先记待协调者验证。实现源代码、依赖和硬件配置不属于本轮范围。

#### 改动清单

| # | 文件 | 改动 |
|---|---|---|
| 1 | `docs/guidance/ctre-motor-best-practices.md` 开头 | "非 Pro 新机构默认选 Voltage 系"改为"团队默认持有 Pro 授权，设备支持时先用能力更强的控制；按机构用途选目标与输出（见 §1.3）" |
| 2 | 手册 §1.2 Voltage vs DutyCycle | 补 DutyCycle 掉压跟着降、Voltage 尝试维持请求电压、两者自身不是功率/电流限额（实际预算由 Supply 限流）、Voltage 不保证电流或吸力恒定 |
| 3 | 手册 §1.3 选择原则与机构选择表 | 一句原则（Pro 默认 + 按用途/重要性）加紧凑机构选择表（indexer/intake 滚筒/电梯翻折升降摆臂/shooter 飞轮/直接控扭矩）；FOC 团队标准改为默认 Pro + 设备支持显式 true；worktree proLicensed=false 保留快照事实但不据此决定新机构默认授权 |
| 4 | 手册 §3.7 Java 骨架 | `VoltageOut` 示范改 `withEnableFOC(true)` 并简化注释；其他 Java 逻辑保留 |
| 5 | spec/plan/tasks/test-plan/report | 同步当前选择原则与 r9 简短变更记录 |

#### 实施流程

| 输入 | 动作 | 结果 | 失败下一步 |
|---|---|---|---|
| 用户授权 + r8 手册 | 按改动清单 1-4 最小调整手册 | 手册开头/§1.2/§1.3/Java 骨架一致反映 Pro 默认与按用途选择 | 文字矛盾或遗漏，修后继续 |
| 手册修正完成 | 同步 spec/plan/tasks/test-plan/report 当前选择原则与 r9 变更记录 | r9 记录一致，旧 r5-r8 历史保留 | 记录不一致，修后继续 |
| 同步完成 | 协调者检查选型表、API、链接和示例编译，独立复核 | r9 文档检查完成，待用户验收；结果见 report 顶部 | 不通过回相应步骤 |

### 1.15 r10：子系统 AGENTS 仿真边界短节 + 入口同步

r10 简单文档修正（用户授权直接实施最后验收）。子系统 AGENTS 加"仿真边界"短节，module-template/development/手册 §5.2 入口同步。手册仅补 §5.2 检查项，其余正文与 Java 骨架保持原样；接入指南、依赖、生成输入、运行源码和 template 代码未改。协调者定向检查与独立第二轮复核已完成，实际结果见 report 顶部。

#### 改动清单

| # | 文件 | 改动 |
|---|---|---|
| 1 | `src/main/java/frc/robot/subsystems/AGENTS.md` | 加"仿真边界"短节（3 bullets + 闭环链 + 验收原则），位于"周期与运行模式"与"设备相关文档"之间 |
| 2 | `docs/reference/module-template.md` | 模板示例段补一句：模板内简单 Sim 是输入输出示意，不能复制为 CTRE 控制验收实现；指向子系统 AGENTS 仿真边界节 |
| 3 | `docs/guidance/development.md` | Sim IO 实现与仿真验收节末补一段指向子系统 AGENTS 仿真边界节 |
| 4 | `docs/guidance/ctre-motor-best-practices.md` §5.2 | 检查清单加一个短条目链接子系统 AGENTS 仿真边界节 |
| 5 | spec/plan/tasks/test-plan/report/research | 同步 r10 范围、证据与验收计划 |

#### 仿真边界短节拟议内容

- **机构/环境物理**由 Sim IO 或独立物理模型负责；厂商设备行为用官方仿真，不自建控制器。
- **REAL/SIM 复用**设备配置、控制请求、单位转换、状态信号读取；Sim IO 只接物理模型与 SimState 回填。
- **设备创建边界**：SIM 可创建厂商桌面仿真设备；真实硬件仅 REAL 且 commissioning 成立时创建；REPLAY 不建设备；主周期顺序与线程约束不变。

闭环链：共用 IO 下发请求 → 官方设备仿真输出电压/电流 → 机构模型积分 → 按物理传动比回填 RawRotorPosition 和 RotorVelocity（远端传感器也更新其官方 SimState）→ 共用 IO 读取反馈。机构模型可有传动、惯量、重力、摩擦、限位与接触。

验收应确认经过同一配置/请求/反馈链，能发现配置/控制错误；理想运动模型只能验证上层逻辑，不可当 Phoenix 控制链验收。

#### 实施流程

| 输入 | 动作 | 结果 | 失败下一步 |
|---|---|---|---|
| 用户授权 + r9 子系统 AGENTS | 按改动清单 1-4 最小调整 | 子系统 AGENTS 含仿真边界节；module-template/development/手册 §5.2 指向该节 | 文字矛盾或遗漏，修后继续 |
| 文档修正完成 | 同步 spec/plan/tasks/test-plan/report/research r10 记录 | r10 记录一致，旧 r5-r9 历史保留 | 记录不一致，修后继续 |
| 同步完成 | 协调者独立做第二轮检查 | r10 文档检查完成，待用户验收；结果见 report | 不通过回相应步骤 |

## 2. 改动对应

| 需求 | 涉及文件或行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-001 | 新增 `docs/guidance/ctre-motor-best-practices.md` | 按 §1.4 五章大纲写正文 | 阅读检查 + `rg '^## '` 章节标题 |
| FR-002 | 手册代码骨架 | 骨架类型引自依赖；`initialize` 不无条件 optimize，拆出可选 `optimizeUnusedSignals()` 单独给条件；含 Follower 三依赖/refreshAll/getAppliedUpdateFrequency；提取实际 Java 块到项目外临时目录用 `javac --release 25` + 项目 compileClasspath 编译；jar 内符号核对 | 临时 `javac` 编译；编译失败须修示例 |
| FR-003 | 版本化证据 | 每条官方约束附 jar 内符号或版本化 Maven 路径 | 阅读检查 |
| FR-004 | 导航链接 | §1.9 列 8 处加链接，CLAUDE 验证不变 | `rg` 链接路径 |
| FR-005 | 记录位置说明 | 手册第 5 章说明写在 Full/Lite 任务 plan 或 spec "技术方案"，Fast path 交付简述适用规则/改动/验证，不因手册新增单独 spec 门槛 | 阅读检查 |
| FR-006 | 合规检查清单 | 手册第 5 章含清单，跟对应规则 | 阅读检查 |
| FR-007 | timesync 前提 | 手册第 4 章含前提 + 不改变声明 + SystemCore 能力不否认 | 阅读检查 |
| FR-008 | DAQ getter 约定 | 手册第 3 章讲正确约定，research 列后续修复任务 | 阅读检查 |
| FR-009 | 条件式必读机制写入 6 个规范路由文件 | r7 前：根 AGENTS 定义完整四要素；r7 后：完整规则迁移到子系统 AGENTS（§1.12），根第 6 节为短导航；§1.9 其余 5 个路由文件在自身职责范围内显式触发并引用子系统 AGENTS，整体覆盖四要素 | 阅读检查 + 步骤表对照；r7 静态验收见 FR-013 |
| FR-010 | 行为验收测真实平台文件读取 | test-plan §4 场景 A-E2，独立只读 Agent，读取发生在 CTRE 技术建议前 | test-plan 独立会话测试 |
| FR-011 | ctre-integration 迁移到 docs/guidance/ | §1.11 迁移决策与逐文件改动 1-9；迁移源用实施时 main 当前正文（e57e574 仅调研快照）；三事实保留；simgui-ds.json 不动是另外边界 | test-plan 静态迁移验收节（文件唯一/全部活跃链接/三事实/源正文只允许迁移链接与互链变化/手册 Java 块逐字未变） |
| FR-012 | 条件式命中接入指南 | §1.11 三类选文规则（拟议原文含参数归属）+ 选文流程引用 §1.10 + bootstrap 示例；module-template/CLAUDE 仅核对不改，frc-debug 引用根选择；r7 后完整规则迁移到子系统 AGENTS（见 FR-013） | test-plan §4 场景 F/G/G2/H/I + 原 A-E2 复测 |
| FR-013 | CTRE 选文规则迁移到子系统 AGENTS | §1.12 迁移决策与逐文件改动 1-11；完整规则从根 AGENTS 第 6 节迁移到 `src/main/java/frc/robot/subsystems/AGENTS.md`；根第 6 节改为短导航；全部活跃引用同步；无需重复编译未变骨架 | test-plan r7 静态验收节（完整规则只存在子系统 AGENTS 一处/根为短导航/全部活跃引用准确/三类选文一致/接入指南正文与 Java 骨架逐字未变）+ 行为验收 A-I |
| FR-014 | 子系统 AGENTS 重写为通用开发规则 | §1.13 拟议全文重写 `src/main/java/frc/robot/subsystems/AGENTS.md`（四节+CTRE 设备节）；根第 6 节"新机构"行改为"新增/修改 subsystem"加两个入口；入口从 CTRE 专用改为通用 subsystem + CTRE 设备按需；手册/接入指南正文与 Java 骨架不变 | test-plan r8 静态验收节（标题/结构/根第 6 节/入口/手册与骨架逐字未变）+ 行为验收（十一例复测 + 非 CTRE 架构正例 + 读文负例） |
| FR-015 | 子系统 AGENTS 仿真边界短节 + 入口同步 | §1.15 改动清单 1-4：共用仿真边界、模板和开发指南入口、手册 §5.2 检查项；手册其余正文、Java 骨架和运行源码保持原样 | test-plan r10 静态验收节；实际结果见 report 顶部 |

## 3. 取舍说明

### 3.1 不建通用 Motor 基类/控制 DSL

三队（2910/1678）有 `MotorIOTalonFX` 通用基类，但本项目模块边界清晰（Drive/vision/lights 各自 IO），通用基类会引入跨模块耦合且与 `docs/reference/module-template.md` 冲突。手册只给规则与骨架，不强制基类。

### 3.2 不照搬全信号 100Hz / 1000Hz

2910 把 Voltage/DutyCycle/TorqueCurrent 全设 100Hz，1678 请求 1000Hz。本项目已有分层频率模式（电气 50 / 里程 250 / 温度 5），手册频率建议必须解释用途与时效预算，不能一刀切 100Hz。Follower 依赖信号按 leader 输出类型 ≥20Hz 底线，非所有信号都拉高。

### 3.3 不照搬参考项目 timesync=true

参考项目（AdvantageKit6766，Phoenix 26.2.0）flywheel/intake/feeder 请求写 `withUseTimesync(true)`，但其 `MotorOutputConfigs.ControlTimesyncFreqHz` 默认 0，Javadoc 明确"when set to 0 Hz, timesync will never be used for control requests, regardless of UseTimesync"。即只写 true 同步未生效。手册收录此真实反例：不能只写 `UseTimesync(true)` 就说同步生效。

### 3.4 不改运行代码

DAQ 回调 getter refresh 语义差异和 feeder 反例都只在手册说明正确约定，不改 `DriveIOPhoenix` 或其他 Java。DAQ getter 语义列为 research 后续单独修复任务，本任务范围是文档+导航。

### 3.5 官方同一家文档/源码交叉核对计为一组依据

CTRE 官方概念文档与 jar 内源码是同一家来源，交叉核对计为一组依据，不当作 3 个独立来源。三队源码只佐证做法，不当独立官方来源，硬件收益未实测。

### 3.6 CAN 信号操作改条件式（r5 已批准）

r4 骨架 `initialize` 无条件 `optimizeBusUtilization`，r5 改为条件式：普通 CTRE 电机调用 optimize 是条件式，操作顺序"列依赖/诊断清单 → 显式设所需频率 → 核实实际频率/总线与数据时效 → 有负载/时效证据或明确负载预算收益才 optimize → 使用后复核依赖/实际频率/诊断"。骨架拆出可选 `optimizeUnusedSignals()` 单独给条件，`initialize` 只 apply+显式设频+失败检查。默认保留厂商普通诊断发布；必要依赖即使主控不读也须发布；高频诊断/SysId 需显式保留。现有 native Swerve 的 optimize 不改 Java 也不判错误。SystemCore 上不以利用率越低越好为目标，看各总线利用率、帧率、丢帧、信号时效；不把压力测试值当项目安全阈值或实车成绩。详见 [research §7](research.md)。

## 4. 复查记录（r8 implementation-complete / verification-incomplete）

r7 实测结果作为 r8 基线（历史）：静态 26 项通过（`/tmp/ctre-guide-r7-static-audit.json`）；行为十一例九项结构检查通过，B/G 失败；整体行为验收未通过，独立语义复核未执行（`/tmp/ctre-guide-r7-latest-reader-audit.json`）。

r8 实测结果：静态 35 项全通过、148 条链接存在（`/tmp/ctre-guide-r8-static-audit.json`）；14 例行为验收已执行，结构 10/14 通过（B/G/K/L 漏读），语义 9/14 通过（B/G/H/K/L 失败），整体行为验收未通过（`/tmp/ctre-guide-r8-reader-audit.json`、`/tmp/ctre-guide-r8-independent-review.md`）。r8 实施项已按用户授权直接执行。最终用户验收待进行。

### 第一轮（作者：内容与结构）

- **AGENTS 范围收窄**：r7 子系统 AGENTS 标题"子系统 CTRE 选文规则"、全文只讲 CTRE 选文。r8 改为"子系统开发规则"，四节（目录与职责含文件布局/周期与运行模式/设备相关文档/模块导航），CTRE 降为设备一节。架构规则来自根 AGENTS §1/§3/§4/§5 和 module-template 已验证的通用架构。
- **重复防御性表述**：r7 子系统 AGENTS 有"共用生命周期""缺文件处理""CAN 信号操作条件式""`--bare`/非自动加载会话"四节重复展开。r8 合并为"设备相关文档"节一段文字（读文档/委派/不可读暂停），CAN 操作只给手册第 3 章链接，API 清单和验收详情放对应文档或 test-plan。
- **根导航覆盖**：r7 根第 6 节只有 CTRE 行指向子系统 AGENTS。r8 将现有"新机构"行改为"新增/修改 subsystem"，先读列加入共用 AGENTS 与模块模板两个入口，使任意 subsystem 任务都能发现共用规则。

### 第二轮（独立只读评审：r8 文档复核，历史草稿复查）

独立评审见 `/tmp/ctre-guide-r8-independent-review.md`（修正版）与 `/tmp/ctre-guide-r8-first-review.md`（第一轮）。初轮独立评审见 `/Users/yuhao1118/frc-workspace/frc-2027/.trae/ctre-guide-r8-review.txt`（历史，混入 r7 的 26 项统计、错引 C/H 句子，已由独立 GLM 修正，以修正版结论为准）。结论：4 项最小修正已在本轮落地：

| 问题 | 评审修正要求 | 处理结果 |
|---|---|---|
| P17 标题风格 | "资源与周期/模式边界"改为"周期与运行模式" | 已改 |
| P13+P2 vendor 专属词 | 拆 Localization bullet，Phoenix 移出通用节 | 已拆，通用节只留"需位姿时读 Localization"；Phoenix 诊断约定留底盘规则 |
| T3/P11 步骤表缺角色 | 表前补"由实施者执行，验收由独立只读 Agent 完成" | 已补 |
| P4 根导航双行歧义 | 不新增行，更新现有"新机构"行加两个入口 | 已改为"新增/修改 subsystem"，先读列加入共用 AGENTS + 模块模板 |

### 完整 43 项检查（历史草稿复查，依据初轮独立评审 .trae/ctre-guide-r8-review.txt）

> **修正记录**：初轮独立评审混入 r7 的 26 项统计、错引 C/H 句子，已由独立 GLM 按实际规则文件和日志修正。修正版见 `/tmp/ctre-guide-r8-independent-review.md`，以修正版结论为准。下表为初轮草稿复查记录，保留作历史。

| 编号 | 结论 | 依据 | 处理 |
|---|---|---|---|
| G1 | 未命中 | 主张清晰：重写为通用子系统开发规则，架构在前，CTRE 降为设备一节 | 无需处理 |
| G2 | 未命中 | What→How→When→Where 四节顺序清晰 | 无需处理 |
| G3 | 未命中 | 删 r7 四节防御性表述、CTRE 降为设备节、详例归 module-template | 无需处理 |
| G4 | 未命中 | CTRE"不触发"反例：纯轨迹/定位算法、CANdle、PhotonVision | 无需处理 |
| G5 | 未命中 | 拟议 subsystems/AGENTS.md 为短规范文件，plan r8 节在技术方案上限内 | 无需处理 |
| G6 | 不适用 | spec/plan 文档，非飞书正文 | 无需处理 |
| G7 | 不适用 | 用户口头复述尚未执行，评审者复述不代判 | r8 批准后由用户执行 |
| G8 | 命中 | plan §4 第一轮为写作者记录，非独立结论 | 本轮独立评审即第二轮 |
| G9 | 命中 | 43 项逐条见本表，命中项已修或接受现状 | 命中项已修，见各行处理 |
| G10 | 未命中 | 每节直接服务于"子系统开发规则"定位 | 无需处理 |
| G11 | 未命中 | 迁移实施流程表 4 行动作列分别以不同入口开头 | 无需处理 |
| G12 | 未命中 | 四节无重叠，与 module-template 和根 AGENTS 分工明确 | 无需处理 |
| G13 | 不适用 | 短规范文件无收紧需求，实施顺序表隐含表达 | 无需处理 |
| P1 | 未命中 | 开头一句话给结论，无堆砌标识符 | 无需处理 |
| P2 | 未命中 | CTRE 触发证据 API 清单是触发识别所必需 | 无需处理 |
| P3 | 未命中 | 四节主载体依次为表格/bullet/表格+bullet/链接列表 | 无需处理 |
| P4 | 未命中 | 目录用表格、周期用 bullet、CTRE 选文用表格、导航用链接列表 | 无需处理 |
| P5 | 命中 | "周期与运行模式"5 条 bullet 全为第一层，关联 P13 一条需拆 | P13 已修，接受纯清单一层 |
| P6 | 未命中 | 规范文件无高亮块 | 无需处理 |
| P7 | 未命中 | 目录表"角色"为主列，CTRE 表"任务"为主列 | 无需处理 |
| P8 | 未命中 | 表格简单，无需嵌套 | 无需处理 |
| P9 | 未命中 | Subsystem/Config/Assembly/IO 在目录表中直接定义 | 无需处理 |
| P10 | 不适用 | 无对比表需求 | 无需处理 |
| P11 | 命中 | 迁移实施流程表缺"角色" | 已补表前角色说明 |
| P12 | 命中 | 拟议全文无例子 | 接受现状：规范文件不强制举例，详例由 module-template 维护 |
| P13 | 命中 | 一条 bullet 用分号串 3 个独立判断，含 vendor 专属词 | 已拆 bullet，Phoenix 移出通用节 |
| P14 | 未命中 | 所有段落均在 3 行内 | 无需处理 |
| P15 | 不适用 | 规范文件不含图组件 | 无需处理 |
| P16 | 不适用 | 规范文件不含作证图片 | 无需处理 |
| P17 | 命中 | "资源与周期/模式边界"用斜杠混合两概念 | 已改为"周期与运行模式" |
| P18 | 未命中 | 无防御性表达，r7 四节已合并为一段 | 无需处理 |
| P19 | 未命中 | 拟议全文即为 Markdown 草稿 | 无需处理 |
| P20 | 未命中 | r8 是重写，按新文档处理 | 无需处理 |
| P21 | 未命中 | 无 emoji 或表头底色 | 无需处理 |
| P22 | 未命中 | 开头 1 行结论 + 1 行模板引用 | 无需处理 |
| T1 | 未命中 | 迁移实施流程表 4 行覆盖重写→根导航→入口同步→验收 | 无需处理 |
| T2 | 不适用 | 规范文件步骤表无代码列 | 无需处理 |
| T3 | 命中 | "动作"列缺"谁" | 已补表前角色说明 |
| T4 | 未命中 | 读者可复述重写→改根导航→同步入口→验收 | 无需处理 |
| T5 | 不适用 | 规范文件无可截界面 | 无需处理 |
| T6 | 未命中 | 迁移表 4 列无冗余，表头素色 | 无需处理 |
| T7 | 未命中 | 4 行动作列分别以不同入口开头 | 无需处理 |
| T8 | 命中 | 第一轮为写作者记录，非独立结论 | 本轮独立评审即第二轮，已完成 |

### shape_scan 候选处理

shape_scan 已由协调者运行，完整输出在 `/tmp/ctre-guide-r8-common-shape.log`。新方案主要候选：重复入口表（已合并为一张表）、长导语（已压短）、重复段落（CAN 信号操作条件式等已合并）、过长标题（已改"周期与运行模式"）。旧记录中的代码/路径/步骤表为技术证据，按用途判断保留。简单规则文件不为扫描候选加装饰或无关图。

### 遗留项

- FR-014 静态验收已完成（35 项全通过，`/tmp/ctre-guide-r8-static-audit.json`）。
- FR-014 行为验收已执行，14 例中 5 例失败（B/G/H/K/L），整体未通过。B/G 已有清楚规则仍被模型跳过，记录真实失败及建议错误；不靠加重规则措辞或给普通 case 追加手册提示来变相通过。源文档无明确歧义需修正。最终用户验收待进行。
- 规则实施文件（子系统 AGENTS、根 AGENTS、路由文件）已按用户授权直接实施。

## 附录：r7 复查快照

r7 两轮复查记录作为历史快照保留。证据：`/tmp/ctre-guide-r7-review.jsonl`。主要修正：根短导航压成一行；父目录路径 `../AGENTS.md` 修正；G 场景补读电机手册（底盘生成/装配类要求三份完整 Read）；四例执行按实际结果更新。r7 行为验收十一例九项结构检查通过，B/G 失败；整体行为验收未通过，独立语义复核未执行——r8 重组通用规则后已复测（14 例，结构 10/14 通过、语义 9/14 通过，整体未通过）。
