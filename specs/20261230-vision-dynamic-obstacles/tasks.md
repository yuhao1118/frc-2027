# 实施清单

- [x] 在独立工作区核对 #39 的源分支、原 spec、版本、调用链和仿真现状，写出[本次评审范围](spec.md)及[源码依据](research.md)。
- [x] Yuhao 已批准当前方案，获准范围已写回 `spec.md`。核对 #39 的最终提交与合入 main 后的文件树一致，独立分支已切到合入基线。
- [x] F1　按[实施计划](plan.md)配置可选检测镜头和独立试验车。把同一次物理采样接入曝光回调，保留标签镜头、预热、遮挡、关闭和原碰撞工况。
- [x] F1、F4　将 `AprilTagFrame` 更名为 `AprilTagDetectionFrame`，同步两个适配器、IO、观测转换、测试、整车日志判读和 Python 结构注册。保留标签字段及日志路径。
- [x] F1、F4　把 `Vision` 中标签专属的筛选、去重、分组、诊断和告警移入 `AprilTagDetector`。用原输入复核两家相机的发布结果和健康语义。
- [x] F1、F4　新增 `RobotDetectionFrame`。一次读取后按相机职责分流，记录和恢复相机标称配置及两类帧，更新查询工具。确认 REAL 与 SIM 使用相同厂商读端，REPLAY 不创建设备。
- [x] F2　在 `Vision.updateInputs()` 内依次调用 `aprilTagDetector.update(inputs, now)`、`drive.publishState()`、`robotDetector.update(inputs, now)`。移除容器和视觉测试里的重复位姿发布。`RobotDetector` 按曝光时刻查底盘历史，单次遍历提取最新有效曝光的全部目标，清除过期目标，直接更新 `ObstacleState`。检查无标签、重置前的旧曝光和调度期间重置。
- [x] F3　`PathPlannerBridge` 持续更新原生全场占用，命令只消费栅格。删掉实验性取路记录和车辆逐帧判断日志，保留障碍和控制数据。核对取消、空闲、多点起步及失效。
- [x] F1–F4　从调用处检查职责，补必要的普通回归和整车判读，同步架构、模块规则、相机边界、日志及使用入口。保留原场景，不改 #39 的任务记录。
- [x] 依[测试计划](test-plan.md)控制累计预算，核对首次失败和未验证项。对照[完成标准](../../docs/guidance/spec-driven-development.md#完成标准)复核实际目录、完整差异和未跟踪文件，写 `report.md` 后交 Yuhao review。已获准提交和推送独立分支、发起 PR。合入由评审者处理。
- [x] F4　[无检测源碰撞恢复](report.md)按默认摆位复测通过。仅将横穿试验车的固定驱动窗口提前 0.4 s，保持原碰撞和停稳要求。
