# 消除桌面仿真 CI 随机失败 Lite Spec

日期：2026-12-25；r1；approved，用户于 2026-12-25 18:17（北京时间）确认。基线：`df415f9e107628f5da623f9430ffa86dae52a432`。

## 1. 需求与边界

让 CI 能稳定区分真实功能问题和仿真宿主、设备状态帧的偶发异常，不靠不断重跑碰运气。[原 CI 三轮结果](https://github.com/yuhao1118/frc-2027/actions/runs/51762297288)：先后两处失败，第三轮相同代码全绿。

保留电梯 0.05 V 容差、活动期间零物理丢时、零队列溢出。只改测试和 CI，必要时同步验收文档；不改控制、电源模型、物理模型、日志契约或厂商版本。若证据指向运行链路本身，先修订方案，不用重试掩盖真故障。

## 2. 现状与方案

**电梯供电测试。** `ElevatorResetTest.bothSimulatedControllersSeeTheSharedBattery()` 报告预期 9.0 V、实测 11.325 V。不是容差过严。当前 CTRE 100 Hz 设频后固定约 200 ms 轮询 `refresh()`，未核对实际设频或写入后的新帧。供电差究竟来自旧帧、过渡值、HAL 输入还是模拟设备尚未确定。

- 建立有效无负载基线，再验证 150 A 压降和无负载恢复。每阶段检查 HAL 实际交给 `lift.readOutputs` 的电压，沿原链路对两电机各写一次。
- 保持两台电机独立状态信号，记录设备实际发布频率，沿用现有频率而不额外发送设频命令；以切换前后的 CTRE system timestamp 判断有效新帧，用单独的宿主单调时钟设置有界等待。参考 [CTRE 仿真文档](https://v6.docs.ctr-electronics.com/en/latest/docs/api-reference/simulation/simulation-intro.html) 和 [当前 Phoenix 6 源码](https://maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java/26.70.0-alpha-2/wpiapi-java-26.70.0-alpha-2-sources.jar)。CAN 2.0 默认 4 Hz（250 ms），不得把请求设频等同于实际频率。实测帧收敛时间和时钟行为后确定有限等待期限，原则上不改变数值判据。
- 超时报告电机 ID、阶段、HAL 真值、实际频率、状态、帧时间和读值；不补写电压或反复推进机构，不用输出电压代替供电读回。持续新帧错误仍失败。

**物理时钟。** 第一轮源 WPILOG：启用后 1.516 s 设备读取耗时 20.848 ms（P95 约 0.071 ms），下次回调间隔 25.005 ms，MuJoCo 求解约 0.954 ms。20 ms 追赶预算导致丢掉 5 个 1 ms 子步。不是 MuJoCo 算力不足；暂无法区分 CTRE 调用与 OS 抢占。输入会话完成，但正式功能断言未执行。

- CI 先关闭不必要的模拟相机视频流（`-Dfrc.sim.vision.streams=false`），保留 AprilTag 投影与定位。根据同环境重复样本判断是否要隔离 runner 负载或限制构建并发。默认仍零丢时；不能把少推进的物理步当通过。
- 若降低负载仍有随机丢时，先定位设备读取与线程调度，再评估确定性场景时钟/执行调度方案。改变运行链路、追赶预算或物理时钟契约超出本次 Lite，须重新评审。
- 只在必要且经确认时，对明确时钟证据无效独立重跑一次作为兜底；保留原报告，连续无效仍失败。禁止自动重试业务断言、物理模型、电池故障或进程异常。不靠这个兜底证明稳定性。

| 预计文件 | 职责 |
| --- | --- |
| `src/test/java/frc/robot/subsystems/elevator/ElevatorResetTest.java` | 验证两台电机新帧、HAL 和供电变化，完善诊断 |
| `.github/workflows/ci.yml` | 关闭多余视频流，依据样本减少宿主争用 |
| `src/simtest/java/frc/robot/drive/ArenaChecks.java`（条件） | 仅当批准采用时钟无效的有限重试时明确无效类型 |
| `docs/guidance/acceptance.md`（条件） | 若区分证据无效与功能失败，维护现有说明 |

沿用现有测试、场景和框架入口，不新增通用等待类、管理器或生产接口。阅读入口：电梯测试中的真实供电调用；整车从 CI→`simAcceptance`→`RobotBehaviorTest`→`ArenaChecks`。强队对比不适用：此问题依赖特定 Phoenix alpha 和本项目物理验收，以上使用对应版本原始源码与 CI 证据。

| ID | 行为 | 验收标准 |
| --- | --- | --- |
| FR-001 | 电梯供电测量只接受有效、切换后的新帧 | 两台电机独立通过 9 V/12 V、0.05 V；错误值或旧帧不能通过 |
| FR-002 | 降低整车 CI 宿主负载 | 独立运行零丢时、零溢出；全部行为检查通过 |
| FR-003 | 证据可信 | 记录所有运行；不将宿主无效与业务失败混为一谈 |

## 3. 实施与验证

按 [tasks.md](tasks.md) 和 [test-plan.md](test-plan.md) 执行。同环境记录基线与修订后样本；不能把有限样本宣称成永久零随机失败。

## 4. 修订记录

| Revision | 改变 | 文档 | 用户确认 |
| --- | --- | --- | --- |
| r1 | 初版 | spec、tasks、test-plan | 2026-12-25 18:17 用户确认 |

## 5. 最终结果

实施中。第一版完整 CI [51769876612](https://github.com/yuhao1118/frc-2027/actions/runs/51769876612) 通过；第二次 [51770534773](https://github.com/yuhao1118/frc-2027/actions/runs/51770534773) 失败于电梯额外的状态帧设频命令超时，尚未进入供电验证。因此删除与共享供电验证无关的额外设频命令，仍记录实际频率并要求每台电机的有效新帧及原电压精度。临时对照 [51770534836](https://github.com/yuhao1118/frc-2027/actions/runs/51770534836)：旧版 teleop 10/10，候选 19/20（一次 0.291 s 丢时与 CAN 配置错误，未通过）；电梯 30 次调用使用未限定 Gradle 任务名，匹配了无该测试的 :simulation:test，全部属于测量脚本错误，不能作为电梯结果。修正为 :test 并重新采样。已核对历史 CI 原始源日志、JUnit XML 和对应厂商源码；Dot 云已备 JDK25/CMake，但 Gradle Java 网络下载不可达，尚无本地业务测试结果。使用 GitHub CI 验证并报告真实次数和缺口。
