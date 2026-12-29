# 环境与依赖

本项目使用 Java 25 和 WPILib 2027 alpha，面向 macOS、Linux、Windows 开发。先安装编译必需项，再按生成、仿真或部署任务补工具；从零搭建的完整命令见 [工作区搭建](workspace-setup.md)。

## 1. 编译必需项

| 项目 | 要求 | 安装或获取方式 |
| --- | --- | --- |
| Git | 2.31+；初始化命令使用 `--path-format=absolute` | [Git 官方安装](https://git-scm.com/downloads)或系统包管理器 |
| JDK | 25，完整 JDK，不只是 JRE | WPILib 自带 JDK，或 [Temurin 25](https://adoptium.net/temurin/releases/?version=25)；设置 `JAVA_HOME` 和 PATH |
| WPILib / GradleRIO | `2027.0.0-alpha-8` | 安装对应操作系统和 CPU 的 [官方发布包](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.0.0-alpha-8)，包含本地 Maven 与原生库 |
| Gradle | Wrapper 固定 `9.4.1` | 用仓库的 `gradlew` / `gradlew.bat`，首次运行自动下载，不安装全局 Gradle |
| 构建与测试库 | Spotless `8.6.0`、googleJavaFormat `1.28.0`、JUnit Jupiter `5.10.1`、Gson `2.13.1` | `build.gradle` 声明，Gradle 自动获取 |

确认 `java -version`、`javac -version` 和 Wrapper 的 `--version` 使用 JDK 25。IDE 的 Java/Gradle JVM 也应选择它，避免终端与 IDE 用不同版本。

首次构建需要访问 Gradle、Maven 和 vendor 仓库；离线使用先按 [WPILib 离线安装指南](https://docs.wpilib.org/en/latest/docs/zero-to-robot/step-2/offline-installation-preparations.html)准备工具和依赖。机器人程序使用预编译 JNI。桌面物理和全量测试另需 CMake 3.24+、C 编译器和构建工具，见[桌面仿真](workspace-setup.md#桌面物理库)。

## 2. WPILib 目录

当前 `settings.gradle` 在以下目录寻找本地 Maven。`2027_alpha7` 是代码中的目录名，GradleRIO 的依赖版本仍是 alpha-8，不能只改目录名来升级依赖：

| 系统 | Maven 搜索位置 |
| --- | --- |
| macOS | `~/.wpilib/2027_alpha7/maven` |
| Linux | 有效的绝对 `XDG_DATA_HOME` 下的 `wpilib/2027_alpha7/maven`；未设置、空值或相对路径时为 `~/.local/share/wpilib/2027_alpha7/maven` |
| Windows | `%PUBLIC%\wpilib\2027_alpha7\maven`；未设置 PUBLIC 时用 `C:\Users\Public` |

安装后核对搜索目录内确有本项目需要的 alpha-8 依赖。安装位置不同时按官方安装方式提供相应 Maven 依赖；不要靠旧电脑的 Gradle 缓存宣称新电脑也能构建。`JAVA_HOME` 可以指向任意位置的 JDK 25，不受 Maven 搜索位置限制。

具体系统前提见 [WPILib 安装指南](https://docs.wpilib.org/en/latest/docs/zero-to-robot/step-2/wpilib-setup.html)。macOS 安装器要求 Xcode Command Line Tools；Windows 与 Linux 的系统运行库也应按官方安装说明准备。

## 3. 项目依赖

版本以 `build.gradle`、Wrapper 配置及实际 `vendordeps/*.json` 为准。以下是当前值，更新依赖时同步更新文档，不能把“跨平台”理解为可以任意混用版本：

| 依赖 | 当前版本 | 来源与作用 |
| --- | --- | --- |
| MuJoCo | `3.11.0` | 仅桌面仿真库使用。[官方发行版](https://github.com/google-deepmind/mujoco/releases/tag/3.11.0)，Apple Silicon 取[官方 wheel](https://pypi.org/project/mujoco/3.11.0/) 内的 C 库和头文件。具体来源与版本见 [CMake](../../simulation/core/CMakeLists.txt) |
| AdvantageKit | `27.0.0-alpha-7` | `AdvantageKit.json`，日志与原始输入回放 |
| Commands v3 | vendor 定义 `1.0.0`，Java artifact 使用 `wpilib` 版本 | `CommandsV3.json`，调度与资源所有权 |
| Phoenix 6 | `26.70.0-alpha-2` | `Phoenix6.json`，底盘与设备 API / 仿真 JNI |
| PathPlanner | `2027.0.0-alpha-4.1` | `PathplannerLib.json`，LocalADStar 搜索、位姿反馈与最终轮组约束解算 |
| ChoreoLib | `2027.0.0-alpha-3` | `ChoreoLib.json`，保留官方依赖，三桩只读编辑点 |
| PhotonVision | `dev-v2027.0.0-alpha-2-90-g36248706` | `photonlib.json`，相机结果与视觉解算；相机端版本需匹配 |
| LimelightLib 2 | `2027.1.9-alpha7` | [LimelightLib-alpha7.json](../../vendordeps/LimelightLib-alpha7.json)，可选的 MegaTag1 整帧读取和官方 LimelightSim，无新增 JNI |
| VisionRuntime | WPILib `2027.0.0-alpha-8`、OpenCV `2027-4.13.0-3` | `VisionRuntime.json`，补充 apriltag、cscore、cameraserver、OpenCV 的 Java/JNI |

这些库由 Gradle 获取，不需逐个手工安装。VisionRuntime 是本项目对 alpha-8 默认依赖集合的补充，当前不能删除；依赖声明见 [VisionRuntime.json](../../vendordeps/VisionRuntime.json) 和 [构建配置](../../build.gradle)。

## 4. 工具分类

只编译主程序（`./gradlew :compileJava`）核对第 1–3 节即可。运行普通测试或全量构建还需第 1 节所列 CMake 和 C 工具链，因为根 `test` 依赖 `:simulation:buildPhysics`。新电脑完整搭建还要逐项核实 4.1、4.2 和 4.3，按[工作区搭建](workspace-setup.md)安装、验证和报告缺项。单项排障只补该任务缺少的工具。第 4.4 节按需选用。

版本/平台/安装来源由本节维护；RobotPy 数据读取 SDK 的具体包输入由 [scripts/requirements-agent.txt](../../scripts/requirements-agent.txt) 维护；Skill 引用它们，不复制版本规定。

### 4.1 完整工作站

| 工具 | 版本与来源 | 怎么判断就绪 |
| --- | --- | --- |
| Python | [Python](https://www.python.org/downloads/) 或系统包管理器。数据 SDK 要求 3.12+，corvus 脚本要求 3.9+ | 项目外 CPython 3.12 venv 用于读数据。生成脚本只用标准库 |
| corvus | CTRE redist `26.70.0`，`scripts/generate_swerve.py` 下载或 `--corvus` 指定 | 核实工具、版本和通道，安装时不重生成源码 |
| Owlet | CTRE redist `26.70.0` | 核实版本和通道，供 `.hoot` 转 WPILOG 使用 |
| Choreo 应用与 CLI | [官方发布](https://github.com/SleipnirGroup/Choreo/releases) `2027.0.0-alpha-3` | GUI 与 CLI 分别核对，命令行求解成功不能证明 GUI 版本匹配 |
| 数据读取 SDK | [requirements-agent.txt](../../scripts/requirements-agent.txt) 固定四个包 | 可导入 `DataLogReader`，用 SDK 读取 NT、日志及几何数据 |
| AdvantageScope 桌面端 | 随 WPILib 工具或[官方发布](https://github.com/Mechanical-Advantage/AdvantageScope/releases) | 完整安装并可被 CLI 找到。[项目布局与模型](../../dashboards/advantagescope/README.md)另行核对 |
| [ascope CLI](https://github.com/yuhao1118/ascope)（**项目 setup 必选**） | [npm 发布包](https://www.npmjs.com/package/ascope) 全局安装，Node.js 版本按所装包 `engines.node` 选择，配套 npm | 按[安装与自检](workspace-setup.md#ascope-cli)核实 CLI 版本、实际 Node 及桌面端路径 |
| FIRST Driver Station | alpha-7+，[官方发布](https://github.com/wpilibsuite/FirstDriverStation-Public/releases/) / [安装指南](https://docs.wpilib.org/en/latest/docs/zero-to-robot/step-2/first-driver-station-installation.html) | 核实连接本机 SIM，另记选项、使能和手柄实际覆盖 |

corvus 下载目标由 `scripts/generate_swerve.py` 决定：macOS 为 `macosuniversal`，Windows 为 `windowsx86-64.exe`，Linux 为 `linuxx86-64` / `linuxarm64`，下载根 `https://redist.ctr-electronics.com/tools/corvus/26.70.0/`。Owlet 与 corvus 均须显式选 2027-alpha-7 通道（compliancy 21）。ChoreoLib 的库版本不能直接当成任意 Choreo 应用版本的兼容证明。

升级 WPILib 时同步核对 SDK 清单。预发布包的安装与读数步骤见[工作区搭建](workspace-setup.md)。

NT4 协议与 `.wpilog` 文件格式版本稳定；几何数据须用 `robotpy-wpimath` 解码到坐标和单位并实际验证。

### 4.2 标准系统工具

| 工具 | 用途 | 核实 |
| --- | --- | --- |
| 标准 OpenSSH/SFTP 客户端 | 列实车日志目录、下载 wpilog | 先检查可用性，缺少时按系统标准安装方式补齐；不自建 SFTP 服务或改系统 SSH 配置 |
| WPILib DataLogTool | 内置 SFTP 客户端取日志、CSV 导出 | WPILib 自带，可用入口，不强制 |

### 4.3 实车日志连接条件

实车日志在 `/home/systemcore/logs`（SystemCore）或 USB 挂载 `/u/logs`，默认主机 `robot.local`、用户名 `systemcore`、端口 22。

认证沿用本机已配置方式；SSH 配置（如 `~/.ssh/config`）只保存主机/账号/端口和密钥路径，不存密码。比赛无线防火墙可能限制 SSH，真实连接以当前网络可达为条件。首次核实步骤与连接配置见 [工作区搭建](workspace-setup.md)。

### 4.4 按需

| 工具 | 什么时候需要 |
| --- | --- |
| Phoenix Tuner X / Phoenix Diagnostic Server / Caniv | 设备、固件、CAN 诊断 |
| SysId / PathPlanner 桌面应用 / Passerine / WPILibInstaller CLI | 各专项用途 |

AdvantageKit 原生回放与 `replayWatch` 任务已在 `build.gradle` 内，不需单独安装。`build`、普通测试和[无人值守 SIM](acceptance.md#无人值守-sim)需要桌面物理工具链，但无需启动 FIRST DS、SimGUI 或安装观测工具。行为场景需当前年度桌面 JNI，跨年示例仅在目标年度工程运行。完整 setup 仍需逐项核对上方清单。

FIRST DS 在 macOS、Windows、Linux 都有安装入口。macOS 需按提示允许输入监控和本地网络；Linux 手柄访问权限按官方指南处理，不用 Windows 专属工具作为所有平台的前提。

## 5. 平台边界

下表区分依赖声明覆盖与实际验收。操作系统版本基线来自当前 WPILib 官方指南，JNI 覆盖来自当前 vendor JSON，不能据此写成各平台均已运行通过：

| 平台 | 官方系统基线与当前 JNI 声明 | 项目验收 |
| --- | --- | --- |
| macOS Intel / ARM | macOS 15+；桌面 vendor JNI 提供 `osxuniversal` | Apple Silicon 原生 arm64 已构建。当前 MuJoCo 接入仅提供 arm64，Intel 和 Rosetta x86_64 无法跑 SIM 或含物理的全量测试 |
| Windows x64 | Windows 11 64 位；桌面 JNI 提供 `windowsx86-64` | 待对应平台构建与运行 |
| Linux x64 | Debian 13 / Ubuntu 26.04；官方要求 glibc 2.41+，桌面 JNI 提供 `linuxx86-64` | Ubuntu 26.04 已通过 [GitHub CI](development.md#github-ci) 的构建、模拟驾驶站输入测试和 `teleop` 整车仿真。Debian 13 待验证 |
| Linux ARM64 | Phoenix sim / AKit 有相应声明；PhotonLib 与 VisionRuntime 缺少桌面 ARM64 JNI 声明 | 当前不能视为完整视觉仿真运行平台 |
| Windows ARM64 | AKit 有相应声明；Phoenix sim、PhotonLib、VisionRuntime 缺少对应声明，WPILib 官方支持说明也有限制 | 当前不能视为完整桌面运行平台 |

PathPlanner、ChoreoLib、Commands v3 没有自己的 JNI 条目，不把它们列成 ARM 原生库缺口。发现平台缺库先报告具体 artifact、平台和官方支持情况，不通过魔改 vendor 或依赖源码绕过。

## 6. 验证与部署

在当前任务工作区按[快速启动](../../README.md#快速启动)核对构建。完整搭建再按[工作区搭建第 4 节](workspace-setup.md#4-构建与仿真)验证无人值守行为和交互入口，单列 DS 实际连接与手柄覆盖。仅验证编译时无需启动仿真。

JNI 加载或 GUI 出错时保留第一条错误，核对系统/CPU、JDK、官方运行库和实际下载的原生 artifact，不把 Java 编译通过当作仿真已通过。

实车部署另需授权和标定。当前 alpha-8 官方要求 Systemcore image 14+、FIRST DS alpha-7+；Phoenix `26.70.0-alpha-2` 要求匹配 `26.70.x` 固件，启用的相机端需匹配对应 SDK 的版本和数据协议。操作见 [实车标定](calibration.md)，本指南的安装和桌面检查不授权部署或输出真实电压。
