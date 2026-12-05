# 底盘参数迁移与机器人可视化 验收报告

CombatA 硬件身份经重生成进官方常量，`Robot/Components` 5 项纯 robot-relative 可视化在 SIM/REPLAY/AdvantageScope GUI 桌面侧落实。真车设备验收（FR-010）本轮无授权、明确未做。

日期 2026-12-05；Revision r2 approved（桌面验收完成；真车未验）。

分工：GLM 5.2 负责 Java 实现、临时 Java 取证夹具与文档；协调者负责运行 SIM/REPLAY、RobotPy 日志读取、3D 模型放置与 AdvantageScope GUI 截图及独立第二轮复核。

基线 commit `e96491a`，分支 `feature/2026-drive-robot-visualization`，未 commit/merge/push/deploy，main 未改。

## 1 判定矩阵

| ID | 需求 | 判定 | 实际结果 |
| --- | --- | --- | --- |
| FR-001 | CombatA 硬件身份经重生成进官方常量 | PASS | build 通过；生成 `TunerConstants6766` 含 `can_s1`/Pigeon30/旧 ID/offset/ratio/track/wheel |
| FR-002 | 标定增益官方生成 + 边界 apply | PASS(代码+单测) | factory 每次新对象；`configureSlot0` 仅 apply 两个 Slot0；非 OK→`resetFault`→`stop()`；CombatB 不调用；**真实设备未验** |
| FR-003 | 文档澄清生成链与可视化输出契约 | PASS | README/ARCHITECTURE/drive AGENTS/calibration/coordinates-config/logging/dashboards README 均按 r2 更新 |
| FR-004 | 物理模型统一 | PASS | 同一 DriveModel 供 PP 与 PhysicsWorld；Choreo straight/arc 重求解 exit success；CombatB 不回归 |
| FR-005 | SIM 完整驾驶+电梯 | PASS | 2430 帧 wpilog：低位稳定 4.069s@0.201m、高位 9.090s@1.101m、47 帧同时驾驶+电梯、禁用 0V 下落 0.204m |
| FR-006 | 可视化字段正确 | PASS | 5 项纯 robot-relative；最大逐项坐标误差 2.22e-16；height input/output 差 0；运动时 goal/height 差 0.901m |
| FR-007 | REPLAY 重算一致 | PASS | 源 971 次更新，回放 970 次，970 次可比对更新坐标差 0（末次源更新在 EOF 边界不重算） |
| FR-008 | 不伪造通过 | PASS | 三张真实 AS 26.0.0 GUI 截图（低/高/yaw90）；base yaw 89.79° 在 90±2 内 |
| FR-009 | 边界不回归 | PASS | 62 测试 0 失败 0 skip；CombatB/mock 仍不 commission；按钮/auto/定位/100Hz·250Hz/REPLAY 边界不变 |
| FR-010 | 真车可驱动 | 未验收 | 本轮无授权实际部署/输出电压 |

## 2 运行与真实截图

### 2.1 构建与普通测试

`./gradlew build`：BUILD SUCCESSFUL，62 项 JUnit 测试全 PASS，0 失败 0 skip，含新增 `RobotVisualizerTest`(3) 与 `TalonConfigs6766Test`(3)，现有定位/视觉/调度/灯效/自动测试不回归。完整日志与 XML：

- [构建日志](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/build/build-after-60a.log)
- [测试 XML 目录](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/build/)

### 2.2 Choreo 重求解

官方 Choreo CLI 对 `6766-A.chor` 生成 `straight`/`arc`，两条均 `Exit: success`，未手改 traj 采样。`tmax = 1.1469551282051285 = Kt(0.019115918803418806) × 60A`，与 SlipCurrent=60A 及同一 KrakenX60 DriveModel 一致。

- [Choreo 重求解日志](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/build/choreo-final-60a.log)
- [Choreo 生成日志](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/choreo-generate.log)

### 2.3 完整生产 Robot SIM

通过临时 Gradle init 将入口换成 `RobotVisualizationHarness`（`/tmp/frc-drive-visualization.LZ9oXv/`，非生产代码），由 `org.wpilib` 原生 `DriverStationSim`/`GamepadSim` 注入 DS 与手柄。生产 Robot、默认 `TeleopDrive`、D-pad 绑定、调度器、全部 SIM IO 真实运行。

起点 (2,2,0)、seed 6766、蓝方、vision streams false；Java 25.0.2，本机 macOS。`HALSIM_EXTENSIONS=''`，同进程官方 DS，不是 `ds_socket` 远程服务。

夹具左 Y=-0.45 先 0.5s 建立底盘速度，再 Up 短按 0.1s；由默认命令驱动，未直调运动 API。

源日志与运行记录：

- [SIM wpilog 源日志](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/akit_26-12-05_02-29-45.wpilog)
- [SIM 运行日志](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/sim-run.log)（包含全部 `VERIFY_PASS` 与 `DRIVE_VISUALIZATION_PASS` 标记）
- [完整测量结果 acceptance.json](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/acceptance.json)（RobotPy 完整测量，含逐帧组件坐标误差统计、稳定区间、禁用区间、截图选点）

实测数据（2430 帧，跨度 24.308s）：

- 低位稳定 4.068705s@0.201m、高位稳定 9.089567s@1.101m
- 47 帧同时 `driveSpeed>0.10m/s` 与 `absElevatorVelocity>0.05m/s`，跨 0.460094s，driveSpeed≈0.450909m/s、电梯 height 0.200686→1.098783m（[motion-overlap.log](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/motion-overlap.log)）
- 以低位稳定后位姿为基准，最大平移 0.5241848666122294m
- base yaw 稳定 89.7948075527732°（90±2 通过）
- 禁用区间 commanded/applied 最大绝对值均 0V，取禁用区间最低位置算下落 0.20385045019888315m

### 2.4 可视化字段

五组件每帧长度 5、严格 robot-relative。从恢复/记录的实测 `inputHeight` 计算，证实使用实际高度而非 goal。

最大逐项坐标误差 2.22e-16；`height` input/output 差 0；运动时 goal 与 height 最大差 0.9006855907420341m。

组件 4（侧面机构）绝对位姿 `(-0.3302, 0, 0.17145)` 固定，不随 h 变化。

### 2.5 REPLAY 重算

确保 5810 空闲后原生 REPLAY：EOF 自然 exit 0、BUILD SUCCESSFUL。源组件 971 次更新，回放 970 次，970 次可比对更新坐标差 0。

末次源更新在 EOF 边界不重算，故只写「970 次可比对一致」，不写「971 帧全部一致」。边界已精确核实，first 相同、无新增 Replay_only（[replay-boundaries.log](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/replay-boundaries.log)）。

- [回放 wpilog](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/akit_26-12-05_02-29-45_replayed.wpilog)
- [回放运行日志](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/replay-run.log)

### 2.6 AdvantageScope 真实截图

AdvantageScope 26.0.0 实际 GUI 打开上述同一 SIM 日志，assets 父目录选择正确。模型 `1778-2025-demo`。

`base=/RealOutputs/Localization/FusedPose`、`component=/RealOutputs/Robot/Components`。

三张同 `OrbitRobot` 视角及缩放，机身居中，组件位置随机身，电梯正确竖直伸缩，侧面机构固定。截图是实际 GUI，非几何预览/示意图。

低位截图（height 0.201m，电梯收缩），佐证 FR-006/FR-008 低位可视化：

![低位 height=0.201m，电梯收缩，机身居中](file:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/screenshots/robot-low.jpg)

[截图文件](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/screenshots/robot-low.jpg)

高位截图（height 1.101m，电梯竖直伸出），佐证组件 Z 随 h 函数变化：

![高位 height=1.101m，电梯竖直伸出](file:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/screenshots/robot-high.jpg)

[截图文件](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/screenshots/robot-high.jpg)

base yaw 转 89.79° 后高位截图，field 轴转到另一侧，组件随机身、AS 不二次 field transform，佐证 FR-008 yaw 校验：

![yaw 89.79° 高位，field 轴转到另一侧，组件仍 robot-relative](file:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/screenshots/robot-high-yaw90.jpg)

[截图文件](computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/screenshots/robot-high-yaw90.jpg)

模型 GLB 为 1778 公开简化展示模型，非 6766 真车尺寸模型、无独立 wheel mesh，故不声称轮子动画或其它机构物理。6 GLB 原字节已核对，LICENSE 保留。真车 6766 底盘模型 KrakenX60/SystemCore `can_s1` 迁移参数已实现；CombatB 原 Falcon 示例保持，非旧项目 Falcon 来源。

## 3 复现

环境：macOS，Java 25.0.2（`JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk`）。证据根目录 `computer:///Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/`。

普通 build 与测试（62 测试 0 失败）：

```bash
cd /Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/2026-drive-robot-visualization
JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk ./gradlew build
```

SIM（本次取证方式，非生产入口）：临时 Gradle init 把入口换成 `RobotVisualizationHarness`，`HALSIM_EXTENSIONS=''`，同进程官方 DS。

夹具与日志仍在 `/tmp/frc-drive-visualization.LZ9oXv/` 真实路径（init 脚本 `/tmp/frc-drive-visualization.LZ9oXv/robot-visualization-harness.init.gradle`，harness 源 `/tmp/frc-drive-visualization.LZ9oXv/RobotVisualizationHarness.java`）。

正常交互驾驶入口见 [README](file:///Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/2026-drive-robot-visualization/README.md) 与 [workspace-setup](file:///Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/2026-drive-robot-visualization/docs/guidance/workspace-setup.md)，本报告不把临时夹具当持久生产文件。

REPLAY：先停止占用 5810 的 SIM，再用已持久保存的源日志回放，EOF 自然 exit 0：

```bash
cd /Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/2026-drive-robot-visualization
AKIT_LOG_PATH=/Users/yuhao1118/frc-workspace/frc-2027/.trae/2026-drive-robot-visualization/evidence/akit_26-12-05_02-29-45.wpilog \
HALSIM_EXTENSIONS='' \
JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk \
./gradlew run
```

AS 截图：AdvantageScope 26.0.0 打开同一持久源 log（`evidence/akit_26-12-05_02-29-45.wpilog`）。

assets 父目录选本 worktree 的 `dashboards/advantagescope/assets`。

`base` 字段绑 `/RealOutputs/Localization/FusedPose`、`component` 字段绑 `/RealOutputs/Robot/Components`，模型 `1778-2025-demo`。

实施细节、组件位姿公式与生成链两入口说明见 [spec.md](file:///Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/2026-drive-robot-visualization/specs/20261205-2026-drive-robot-visualization/spec.md) §3、[plan.md](file:///Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/2026-drive-robot-visualization/specs/20261205-2026-drive-robot-visualization/plan.md) 改动 1–5，不在本报告展开。

## 4 未验证

- **真车驱动（FR-010）**：本轮无授权实际部署/输出电压；固件/端口/ID/offset 重新实测、native kA 实际生效均未验。本轮禁用 0V 是 SIM 数据，不能当真车验收。
- **CombatA commissioned=true 仅底盘**：B false、电梯 mock false、vision/lights 边界未改；Slot0 只在 CombatA 真实 IO 边界 apply，不 apply 整份 `TalonFXConfiguration`。该路径经静态/普通测试核实，真实设备未验。
- **跨平台 AS GUI**：仅 macOS 本机验证；Windows/Linux 待平台验收。
- **自动路线 SIM**：轨迹重新求解 ≠ straight/arc 完整自动 SIM 行为验收，本轮未运行这两路线。
- **真车自动精度**：mass/inertia 源旧配置导入、非本次实测。
- **未 commit/merge/push/deploy**；main 未改，本 worktree 未提交，基线 `e96491a`。源日志缺 `GitSHA` 字段，不声称带精确 commit 追踪。
