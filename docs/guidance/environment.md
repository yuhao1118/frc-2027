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

首次构建需要访问 Gradle、Maven 和 vendor 仓库；离线使用先按 [WPILib 离线安装指南](https://docs.wpilib.org/en/latest/docs/zero-to-robot/step-2/offline-installation-preparations.html)准备工具和依赖。Java 工程使用预编译 JNI，无需为编译 Java 手工安装 C++ 工具链；安装器和 GUI 的系统前提仍按官方指南处理。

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
| AdvantageKit | `27.0.0-alpha-7` | `AdvantageKit.json`，日志与原始输入回放 |
| Commands v2 | vendor 定义 `1.0.0`，Java artifact 使用 `wpilib` 版本 | `CommandsV2.json`，调度与资源所有权 |
| Phoenix 6 | `26.70.0-alpha-2` | `Phoenix6.json`，底盘与设备 API / 仿真 JNI |
| PathPlanner | `2027.0.0-alpha-4.1` | `PathplannerLib.json`，最终轮组约束解算 |
| ChoreoLib | `2027.0.0-alpha-3` | `ChoreoLib.json`，读取和采样官方轨迹 |
| PhotonVision | `dev-v2027.0.0-alpha-2-90-g36248706` | `photonlib.json`，相机结果与视觉解算；相机端版本需匹配 |
| VisionRuntime | WPILib `2027.0.0-alpha-8`、OpenCV `2027-4.13.0-3` | `VisionRuntime.json`，补充 apriltag、cscore、cameraserver、OpenCV 的 Java/JNI |

这些库由 Gradle 获取，不需逐个手工安装。VisionRuntime 是本项目对 alpha-8 默认依赖集合的补充，当前不能删除；依赖声明见 [VisionRuntime.json](../../vendordeps/VisionRuntime.json) 和 [构建配置](../../build.gradle)。

## 4. 生成与桌面工具

| 工具 | 什么时候需要 | 获取方式 |
| --- | --- | --- |
| Python 3.9+ | 重新生成 CTRE 常量 | [Python 官方安装](https://www.python.org/downloads/)或系统包管理器；脚本只用标准库，无需 pip 依赖 |
| corvus `26.70.0` | CTRE 官方代码生成 | 现有脚本从 CTRE 下载到 `.tools/`，或 `--corvus` 指定已有二进制，无需全局安装 |
| Choreo 官方应用 | 编辑 `.chor`、填写模型、求解 `.traj` | [Choreo](https://choreo.autos/) / [官方发布](https://github.com/SleipnirGroup/Choreo/releases)，选择兼容仓库 2027 项目格式的版本 |
| AdvantageScope | 查看日志、NT 与 3D 识别目标 | WPILib 工具或 [官方发布](https://github.com/Mechanical-Advantage/AdvantageScope/releases)；布局见仓库 `dashboards/advantagescope/` |
| FIRST Driver Station | 交互仿真使能、手柄操作，以及实车操作 | [官方发布](https://github.com/wpilibsuite/FirstDriverStation-Public/releases/) / [跨平台安装指南](https://docs.wpilib.org/en/latest/docs/zero-to-robot/step-2/first-driver-station-installation.html) |

Python、corvus、Choreo 应用都不是编译现有 Java 和轨迹的前提。AdvantageScope 用于观察结果，DS 用于交互操作；`build` 和普通测试不要求先启动它们。ChoreoLib 的库版本不能直接当成任意 Choreo 应用版本的兼容证明。

corvus 下载目标由 `scripts/generate_swerve.py` 决定：macOS 为 `macosuniversal`，Windows 为 `windowsx86-64.exe`，Linux 为 `linuxx86-64` / `linuxarm64`。下载根为 `https://redist.ctr-electronics.com/tools/corvus/26.70.0/`，版本依据见 [CTRE 官方 changelog](https://api.ctr-electronics.com/changelog)。

FIRST DS 在 macOS、Windows、Linux 都有安装入口。macOS 需按提示允许输入监控和本地网络；Linux 手柄访问权限按官方指南处理，不用 Windows 专属工具作为所有平台的前提。

## 5. 平台边界

下表区分依赖声明覆盖与实际验收。操作系统版本基线来自当前 WPILib 官方指南，JNI 覆盖来自当前 vendor JSON，不能据此写成各平台均已运行通过：

| 平台 | 官方系统基线与当前 JNI 声明 | 项目验收 |
| --- | --- | --- |
| macOS Intel / ARM | macOS 15+；桌面 vendor JNI 提供 `osxuniversal` | 本机 macOS 已构建；其他机器仍按自己的环境验收 |
| Windows x64 | Windows 11 64 位；桌面 JNI 提供 `windowsx86-64` | 待对应平台构建与运行 |
| Linux x64 | Debian 13 / Ubuntu 26.04；官方要求 glibc 2.41+，桌面 JNI 提供 `linuxx86-64` | 待对应平台构建与运行 |
| Linux ARM64 | Phoenix sim / AKit 有相应声明；PhotonLib 与 VisionRuntime 缺少桌面 ARM64 JNI 声明 | 当前不能视为完整视觉仿真运行平台 |
| Windows ARM64 | AKit 有相应声明；Phoenix sim、PhotonLib、VisionRuntime 缺少对应声明，WPILib 官方支持说明也有限制 | 当前不能视为完整桌面运行平台 |

PathPlanner、ChoreoLib、Commands v2 没有自己的 JNI 条目，不把它们列成 ARM 原生库缺口。发现平台缺库先报告具体 artifact、平台和官方支持情况，不通过魔改 vendor 或依赖源码绕过。

## 6. 验证与部署

macOS / Linux 从当前任务工作区运行：

```sh
./gradlew --version
./gradlew build
./gradlew run -Dfrc.sim.pose=0,0,0
```

Windows PowerShell 使用：

```powershell
.\gradlew.bat --version
.\gradlew.bat build
.\gradlew.bat run "-Dfrc.sim.pose=0,0,0"
```

`run` 是持续运行进程，验收完用 Ctrl+C 停止；代码变化后先停旧进程再重启。JNI 加载或 GUI 出错时保留第一条错误，核对系统/CPU、JDK、官方运行库和实际下载的原生 artifact，不把 Java 编译通过当作仿真已通过。

实车部署另需授权和标定。当前 alpha-8 官方要求 Systemcore image 14+、FIRST DS alpha-7+；Phoenix `26.70.0-alpha-2` 要求匹配 `26.70.x` 固件，相机端匹配 PhotonVision 版本。操作见 [实车标定](calibration.md)，本指南的安装和桌面检查不授权部署或输出真实电压。
