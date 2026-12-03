# 清理验收记录

冗余资产清理已实施，两条简单路线由官方 Choreo 求解，标准构建及原生闭环仿真通过。
本次完整日志已完成 AdvantageKit 回放；桌面菜单操作、手动驾驶和实车的未测范围单列如下。

## 1. 实施范围

基线为 `715ac1e`，工作分支为 `refactor/standard-toolchain-cleanup`。用户授权“执行 spec”，随后将路线收敛为一至两条简单测试路径；本次保留 `straight / arc`，赛季路线开题后设计。

恢复会话时 HEAD 指向无提交的 main，原任务分支及工作文件仍在。已恢复原任务分支指针，保留现有文件和索引，没有重置工作区、提交、推送或部署。

204 个基线文件逐项核对完成：保留 93、修改 70、删除 23、重生成 5、归档 13。无遗漏或重复，保留及修改项均存在，删除项均已移除，13 个归档文件各有一份历史副本。

## 2. 参数与资产

CTRE A/B 真实 IO 直接使用各自官方生成的底盘及四轮常量。DriveConfig 删除重复设备 ID、零位、增益及硬件重建，共享轮径、传动和轮组位置从标准常量读取；SIM/REPLAY 不构造运动设备。

三个 Config 保留参数、A/B 工厂、标定状态和集合不可变性，删除无调用方的 JSON 往返与固定参数扫描。Vision 统一拒绝相机重复和乱序帧，Localization 保留 reset、采样顺序与历史边界。

- **生成资产**：删除假 Choreo 生成器、ModelExport、ChoreoVars、SwerveSimulationConstants、自定义模型及无人读取的 practice 布局。
- **构建入口**：移除自建校验、PhoenixSmoke、Checkstyle、自定义打包和失效 Gradle 参数；保留官方工具包装、Spotless 与 JUnit。
- **历史材料**：更新活跃文档，旧开发文档标明被替代的要求。纯统计、截图和历史报告迁入 `.trae/archive/`，原始日志不改写。

VisionRuntime 的视觉 Java/JNI 不在 GradleRIO alpha8 默认集合，没有可删重复，保留整个标准依赖配置。两台车仍未 commissioning，默认电流、反馈和极速参数不能当作实车标定。

## 3. 官方生成与构建

### 3.1 模型与路线

本机 Choreo 2026.0.3 的官方应用创建并保存项目模型：54 kg、6 kg·m²、0.0508 m 轮径、6.75 传动比、±0.29 m 轮组位置及 Falcon 电机。

桌面窗口恢复后无法读取编辑器内容，因此本次按 Choreo 标准格式填写路点和约束，再调用其自带 CLI。项目没有计算轨迹样本或轮力，最终 `.traj` 的 snapshot、采样和轮力均由官方求解器写出。

| 路线 | 起终点 | 官方输出 |
| --- | --- | --- |
| straight | `(2,2,0)` → `(4,2,0)` | 48 个样本，2.3341 s |
| arc | `(2,2,0)`，经 `(3,2.25,0.5)`，到 `(4,3,1)`；角度为 rad | 93 个样本，2.52521 s |

两条路线限制平移速度与加速度为 1.5 m/s、1.5 m/s²；弧线角速度上限 1 rad/s。其余五条旧资源、四个对应 OpMode 和临时 NewPath 已删除。

### 3.2 标准入口

| 验证步骤 | 执行入口 | 本轮结果 |
| --- | --- | --- |
| 生成底盘 | <pre><code>python3 scripts/generate_swerve.py</code></pre> | corvus 26.70.0 生成 A/B 原始输出与集成 Java |
| 求解路线 | <pre><code>/Applications/Choreo.app/Contents/MacOS/choreo-cli --chor "$PWD/src/main/deploy/choreo/6766-A.chor" --trajectory straight,arc --generate</code></pre> | 两条均 Exit: success，ChoreoLib 实际装载成功 |
| 标准构建 | <pre><code>JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha7/jdk ./gradlew spotlessApply build</code></pre> | 51 tests，0 failures、0 errors、0 skipped；Spotless、编译与构建通过 |
| Python 检查 | <pre><code>.trae/verification/ruff-env/bin/python -m ruff check scripts</code></pre> | 标准 Ruff 输出 All checks passed |

完整输出、JUnit 结果和原始日志保存在 `.trae/verification/`。本次临时 JUnit 仅使用 WPILib DriverStationSim 驱动完整 Robot 与原生 OpMode；验收后移除临时源码和入口，不建立项目验证管线。

## 4. 闭环仿真

### 4.1 运行方式

最新 `./gradlew run -Dfrc.sim.pose=2,2,0` 已连接 Real Driver Station，菜单实际显示 straight、arc、Hold。

桌面工具打开菜单后，选项点击和键盘操作没有生效，因此没有把 Real DS 手工使能流程写成通过。

路线执行另用标准 DriverStationSim 在两个独立 JVM 中驱动完整生产 Robot：真实时钟、100 Hz 调度、250 Hz 独立物理、PhotonVision NT 往返及原生 OpMode。

两条各运行一次，**均为 SUCCESS**，0 次路线功能失败。

### 4.2 精度与周期

跟踪误差比较物理真值与当周期参考位姿，统计范围为自动运动且未成功的周期；定位误差比较融合估计与物理真值，周期 P99 统计完整使能区间。

| 指标 | straight | arc | 验收目标 |
| --- | --- | --- | --- |
| 跟踪平移 RMS / 最大 | 0.41 / 0.74 cm | 1.91 / 5.07 cm | ≤8 / 20 cm |
| 融合平移 RMS / 最大 | 0.13 / 0.33 cm | 0.51 / 1.37 cm | ≤3 / 8 cm |
| 融合航向 RMS | 0.018° | 0.020° | ≤1° |
| 最终真值位置 / 朝向误差 | 0.49 cm / 0.007° | 1.62 cm / 0.627° | ≤5 cm / 2° |
| 满足位置、朝向及停车速度的最长连续时间 | 3.07 s | 2.99 s | ≥0.15 s |
| 使能期间完整周期 P99 | 3.40 ms | 3.40 ms | <8 ms |

停车速度阈值为平移 ≤0.10 m/s、角速度 ≤0.15 rad/s。以上只说明两条简单路径的本机 SIM 表现，不代表赛季复杂路径或实车精度。

### 4.3 视觉与灯效

三路标签均有独立三维数据，观测到的高度为 0.55245–1.12395 m。灯效设备保持连接、正常写像素并显示蓝方基础色；分区、租期与取消释放由本轮普通测试覆盖。

AdvantageScope 打开本次弧线原始日志，3D Field 显示融合机器人、逐相机 Vision Target 和到墙面标签的绿色连线。截图中 rear 两个标签的 Z 均为 0.552 m，front-right 在该时刻无目标，显示 No values。

![本次弧线日志：机器人到墙面标签的绿色连线，rear 保留三维高度](../../.trae/verification/arc-3d-tags.jpg)

旧保存布局触发版本提示，本次取消导入并在软件原生 3D Field 完成上述显示核对；未验证旧布局的跨版本导入。

## 5. 原生回放

两次源日志均通过 Logger 正常结束写盘，没有截断或改写。按标准入口分别回放：

```sh
JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha7/jdk \
AKIT_LOG_PATH="$PWD/.trae/verification/route-logs/akit_26-12-03_23-43-57.wpilog" \
./gradlew run

JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha7/jdk \
AKIT_LOG_PATH="$PWD/.trae/verification/route-logs/akit_26-12-03_23-44-16.wpilog" \
./gradlew run
```

两次均无 HAL 仿真扩展，正常执行原生 OpMode 并退出，生成 `_replayed.wpilog`。ReplayOutputs 中两条结果均为 SUCCESS，三路标签高度保留，定位与跟踪仍满足上表目标。

| 日志范围 | straight | arc |
| --- | --- | --- |
| 源日志完整周期 / 原生回放周期 | 672 / 671 | 690 / 689 |
| 最终视觉接受计数：源 / 回放 | 358 / 357 | 372 / 372 |
| 回放融合平移 RMS | 0.13 cm | 0.51 cm |
| 回放跟踪 RMS | 0.41 cm | 2.28 cm |

官方 WPILOGReader 在 EOF 不再返回最后一个没有后续时间戳的周期，故回放周期少一。straight 最后一周期的视觉接受计数也随之少一。

回放不是逐值完全相同：arc 航向约差 0.004°，运动统计范围多一周期。记录实际差异，不修改标准读取器或源日志。

## 6. 边界与交付

本次早期旧项目读取失败一次（missing field dimension），旧复杂路径求解主动中止一次；两次锁屏中断桌面编辑。最终两条官方 CLI 求解、两项原生闭环测试、两次回放和最终标准 build 均通过。

本机启动阶段仍出现首次视觉帧未到、watchdog 和周期超时警告；使能区间的 P99 达标，不能据此声称启动阶段无警告。

未验证范围：Real DS 手工菜单使能、旧布局跨版本导入、无连接手柄的手动驾驶、SystemCore/Windows/Linux 实际运行、真实 CAN、电压、固件、CANdle 动画及实车精度。

仿真和回放进程已结束，Driver Station 保持禁用，AdvantageScope 留在本次弧线日志。文档完成两轮审读，处置清单、任务状态和本轮证据已同步。
