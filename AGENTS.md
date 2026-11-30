# 工程规则

这里维护共用的 2027 起始工程。先读 [README](README.md) 和 [架构](ARCHITECTURE.md)，再进入模块规则；当前验收证据在 [Spec 报告](specs/20261130-season-starter/report.md)。

## 硬约束

- 可读性先于压缩代码。遵守 `docs/guidance/code-style.md`；长方法按职责拆分、复杂处补中文短注释，不把三目内联作参数或返回值。
- Java 类型只通过文件顶层 import 引入，不在正文使用包全名；文件开头写 2–3 行中文职责说明。有意义的中间结果独立命名，删除只转抄常量的临时别名。
- 删除内部重复防御，把外部校验集中在边界；按真实变化点使用工厂、策略、组合和状态，保留设备保护和输入时效判定。
- 使用 Java 25、`org.wpilib.*` 和 Commands v2。只有 Drive 占用底盘资源，Phoenix 生成类不是第二个 Subsystem。
- 固定周期：读输入并记录 → 定位 → 调度器 → 灯效。`periodic()` 不重复读取或融合；后台线程只复制缓存并入队。
- 控制读取 Localization 的位姿。Phoenix 内部位姿用于诊断；不得再把它当独立观测融合。物理真值不得读取估计器。
- profile 和模式先确定，再由 IOFactory 创建设备。未知队号与未 commissioning 的 REAL profile 不创建运动硬件；不虚构第二队号。
- 所有输入可记录回放；纯算法传入时间和依赖。禁止在算法中直接访问 CAN、NT 或系统时钟。
- 生成文件修改输入并重生成，禁止手改。物理模型变更同步导出路径，并检查模型/文件校验和。
- PathPlanner generator 负责一次离散化和最终轮力；不叠加两套相同前馈。模块顺序固定 FL、FR、BL、BR。
- 不提交、推送、部署、刷固件或操作真实电压，除非用户明确要求相应动作。
- 在任务分支工作，分支与验收记录遵守 `docs/guidance/git-workflow.md`。严重第三方兼容问题先停止受影响的验收并报告证据和方案，不改厂商依赖或打补丁绕过。

## 任务导航

| 任务 | 先读 | 必要验证 |
| --- | --- | --- |
| 新机构 | `docs/reference/module-template.md` | REAL/SIM/REPLAY 边界、禁用与取消；实际 IO 才能接入 |
| 底盘/定位 | 本模块 AGENTS、坐标配置、日志契约 | 普通测试；改模型或融合后运行 `validateSeason` 和原生回放 |
| 自动/辅助 | 自动 AGENTS、标定与调参 | 连续段、稳定到位、超时、接管和模式切换 |
| 灯效 | 灯效 AGENTS | 分区仲裁、租期、释放、断连恢复；实机动画另测 |
| vendor/生成 | `generation/`、迁移记录 | `build`、`verify_assets.py`、SystemCore 打包与桌面 JNI |

结果报告区分普通测试、闭环仿真、原生回放和实车。不能把未运行的平台或未标定参数写成已通过。
