---
name: frc-observe
description: 判读验收场景、为验收报告截取 AdvantageScope 画面、查看仿真或日志时使用。查字段、选临时 RobotPy 代码或现成脚本采集分析；实车经标准 SFTP 列候选→下载→读元数据/事件确认目标运行→SDK 读取。触发：要查位姿/轮组/定位质量/调度事件、要导出 CSV、要核对源日志与回放、要取实车日志排查。
---

# frc-observe：观测与取证

## 触发时机

- 需要用 AdvantageScope 观察仿真、检查模型、回看日志或为验收报告截图。
- 需要读 NT 实时字段或 `.wpilog` 历史数据，回答一个关于实际行为的问题。
- 需要导出某时段某字段的 CSV，或核对源日志 `/RealOutputs/` 与回放 `/ReplayOutputs/` 同名字段。
- 需要经标准 SFTP 取实车日志并匹配某次运行。

## 先读

- [日志契约](../../../docs/reference/logging.md)：字段含义、单位、NT/源日志/回放路径对应与排障映射。
- 训练日志先查[证据有效性](../../../docs/guidance/acceptance.md#判断训练记录是否有效)，再从[驾驶布局](../../../dashboards/advantagescope/README.md#驾驶训练场)对齐物理真值、估计、接触和电压。只看源日志时不用启动 SIM。
- [环境与依赖](../../../docs/guidance/environment.md)：实车 SFTP 主机/账号/日志目录、SDK 版本与安装。

## 输入

- 要查的问题、字段名、大概时间段、机器人代号与路线名。

## 动作

### 行为验收

按[验收操作](../../../docs/guidance/acceptance.md)核对本次命令、参数、输入会话和 JUnit 结果。沿用[本需求的剩余时间](../../../docs/guidance/spec-driven-development.md#验收预算)。已有断言覆盖目标就引用结果。还有具体疑问时，从同一份源日志按[场景](../../../docs/reference/verification-scenarios.md)查看相关时段的输入、调度、输出和实际运动。区分缺字段、未使能、拒绝和行为失败。只在需要验证重算时回放代表日志。

### 图形观测与截图

按需用 [ascope CLI](../../../dashboards/advantagescope/README.md#命令行观测) 选择项目资产、SIM 或指定日志。CLI 或桌面端缺失时，交给 [frc-setup](../frc-setup/SKILL.md) 做[单项安装与自检](../../../docs/guidance/workspace-setup.md#ascope-cli)，再重试。核实实际数据源、时间和视图内容，标明无法验证的部分。只查数值可直接走下方流程。

### 本地数据

1. 按 logging.md 的路径对应定位字段：NT 实时 `/AdvantageKit/RealOutputs/<字段>`、源日志 `/RealOutputs/<字段>`、回放 `/ReplayOutputs/<字段>`。
2. 读 `.wpilog` 先用仓库脚本 `scripts/wpilog_query.py`：`fields` 查字段，`values` 把字段按时间合成一张表并导出 CSV，`stats` 看数值分布或各状态时长，`where` 找满足条件的时段，`events` 展开调度事件，`replay-compare` 比较回放前后的两份输出。用项目外 CPython 3.12 venv（`scripts/requirements-agent.txt`）的解释器以 `-I` 运行，命令示例见 [工作区搭建](../../../docs/guidance/workspace-setup.md) 5.2 节。
3. 脚本覆盖不了的分析，或读 NT 实时数据（`pyntcore`，需先 `./gradlew run` 起 SIM 发布 NT4），再写临时 Python，同样用 `-I` 运行；几何数据用 `robotpy-wpimath` 解码 Pose2d/Pose3d 到坐标和单位。
4. 采集、过滤、分析，输出测量、证据与结论。临时脚本和缓存放项目外；原始日志和排查素材留在被忽略的 `logs/` 或 `.trae/`。
5. 临时分析、误差对照和排查脚本只留在会话内。确需长期工具时按[仓库流程](../../../docs/guidance/spec-driven-development.md)处理。

### 实车日志获取

6. 先确认用户已授权访问目标实车。经标准 SFTP 列远程候选，按文件名/时间初筛；本机已配置非交互认证时 `sftp -b <项目外临时批处理文件> systemcore@robot.local`，批处理内容 `cd <日志目录>`/`ls -lt`/`get`，文件放项目外用完即弃。不在下载前用本地 DataLogReader 读远程文件。
7. 把候选下载到本地（被忽略目录）；下载后读元数据（`RobotMode`、`DriveCalibrationVersion`）、`Pathfinding/Name`、`Scheduler/Events` 确认目标运行与时间段。候选多个时输出选择依据（与用户指定机器人/路线/时间及事件一致），不凭空断言唯一。
8. 用 SDK 读字段与时段。仅需重算时按 [frc-run](../frc-run/SKILL.md) 产 `_replayed`，用 `wpilog_query.py replay-compare` 比较同一日志里的 `/RealOutputs/...` 与 `/ReplayOutputs/...` 同名字段。调度事件解析 JSON 核对顺序和时间，单列未配对项。AdvantageScope `File → Open Log(s)` 打开同一 wpilog 做历史播放。
9. **版本对应**：优先核对日志已有 GitSHA/GitDirty/配置诊断字段和部署记录。当前 Robot.java 无 GitSHA/精确部署 commit，记录明确缺口，核对用户部署版本，不将当前 HEAD 当那次实测版本。无独立真值的实车日志只提供估计误差，需要真值时明确下一轮测量。

## 输出

交付[带图验收报告](../../../docs/guidance/acceptance.md#带图验收报告)时必须使用 AdvantageScope 截图。核对数据源、时段、字段与读数，确认截图可读。只将正文引用的截图放进任务的 `assets/`，随报告提交。缺图时说明原因，不自行重绘。

- 测量结果与证据：字段、时段、值、CSV 路径、源/回放对应结论、选择依据、版本缺口说明。

## 下一步

- 证据充分就结束。只有[带图报告](../../../docs/guidance/acceptance.md#带图验收报告)需要截图。
- 发现偏差时保留原判据和实测，先[对照需求](../../../docs/guidance/spec-driven-development.md#验收标准与需求不符时)。实际故障交 [frc-debug](../frc-debug/SKILL.md)，不为练习误差自动追加试跑。
- 实车 SFTP 端点不可达时记录实车日志传输未验证，完成所有独立工作；不自建 SFTP 服务或改系统 SSH 配置。
