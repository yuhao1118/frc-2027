---
name: frc-setup
description: 首次初始化或环境缺失时使用。按 environment.md/workspace-setup.md 安装并核实编译、仿真与数据读取工具，确认能仿真并读数据，核实标准 SSH/SFTP 与实车日志连接条件。触发：新电脑、缺工具、构建或读数据失败、首次配置实车日志获取。
---

# frc-setup：环境初始化

## 触发时机

- 新电脑首次搭建，或被告知「装一下环境」「构建跑不起来」「读不到数据」。
- 构建报缺 JDK/Maven/JNI，或观测时发现没有可用的 Python 3.12 venv 读日志。
- 首次配置实车日志获取（SSH/SFTP 连接条件与已配置认证）。

## 先读

- [AGENTS.md](../../../AGENTS.md)：决定哪些操作需要用户批准、分支与操作权限。
- [环境与依赖](../../../docs/guidance/environment.md)：工具版本、来源、三层分类与核实状态。
- [工作区搭建](../../../docs/guidance/workspace-setup.md)：新电脑从零到能跑能读数据的完整步骤。

## 输入

- 当前环境状态：是否已有 JDK 25、WPILib alpha-8 Maven、Python 3.12、DS、AdvantageScope、标准 SSH/SFTP。

## 动作

1. 按 environment.md 核实编译必需项（Git 2.31+、JDK 25、WPILib alpha-8 本地 Maven、Gradle Wrapper 9.4.1）；`java -version` 与 `./gradlew --version` 确认 JVM 是 25。
2. 按需补完整工作站工具：Python 3.12（数据读取 SDK 与 corvus 各自的 Python 要求独立）、corvus/Owlet（显式选 2027-alpha-7 通道）、Choreo 应用+CLI、AdvantageScope、FIRST DS。
3. 创建项目外 CPython 3.12 venv，执行 `<venv>/bin/python -m pip install --pre -r scripts/requirements-agent.txt`，核实 `from wpilog import DataLogReader` 可导入（版本规定在 environment/requirements，不在 Skill 复制）。
4. 核实标准 OpenSSH/SFTP 客户端可用；缺少时按系统标准安装方式补齐，不自建 SFTP 服务或改系统 SSH 配置。
5. 核实实车日志连接条件：主机/账号/端口/日志目录（见 environment.md），确认本机已配置的非交互认证；SSH 配置只保存主机/账号/端口和密钥路径，不存密码。无授权真实端点时不访问真机。
6. 标准构建 `./gradlew build` 与交互仿真各跑一次，确认能编译、能仿真。通过官方 DS 输入需先按 [工作区搭建](../../../docs/guidance/workspace-setup.md) 4.1 节加载 `HALSIM_EXTENSIONS` 对应平台 DS 扩展再启动 SIM，裸 `./gradlew run` 不默认已加载。有工具支持时经官方入口操作（如 DS socket 连接、NT 订阅、AdvantageScope 播放）；工具无法控制的操作（如 GUI 内选路线、使能）记录缺口并请人协助，不扩大自身权限。

## 输出

- 环境就绪确认：列出已核实工具及版本、构建/仿真结果、SDK venv 路径、SSH/SFTP 可用性、实车连接条件状态（已配置/缺端点）。

## 下一步

- 环境就绪交给 [frc-run](../frc-run/SKILL.md) 运行场景，或回到当前任务继续。
- 装工具本身不改持久源码；若需改 build.gradle/vendordeps/依赖，先回 AGENTS.md 分类（属依赖变更，通常 Full）。
