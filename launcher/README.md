# 维护学生工作台

日常使用只打开 [Launcher.sh](../Launcher.sh)。操作见[工作台按键](../README.md#双击打开工作台)，文件关联和工具缺项见[首次打开工作台](../docs/guidance/workspace-setup.md#首次打开工作台)。

## 改哪里

- [Launcher.sh](../Launcher.sh) 按脚本位置切换到工程根，选择 JDK 25，保留当前终端。Git Bash 使用本机格式的 `JAVA_HOME`。在 MinTTY 中检测到 `winpty` 时通过它连接原生 Java 控制台。
- [Launcher](src/main/java/launcher/Launcher.java) 处理输入和状态，[Screen](src/main/java/launcher/Screen.java) 渲染页面，[Gradle](src/main/java/launcher/Gradle.java) 调用根 Wrapper。选项从 [query](query/) 按需查询。只改已支持的地图数据无需重建工作台。
- [独立构建](build.gradle) 只打包 `src/main`、TamboUI Toolkit 和它的 Panama 终端后端。根工程的 Spotless 检查 Java 格式，机器人构建不编译工作台。单独运行下方命令才能验证工作台的测试。

## 更新随工程交付的 JAR

修改工作台源码或升级 TamboUI 后，关闭工作台，按[环境说明](../docs/guidance/workspace-setup.md#1-安装环境)选好 JDK 25。在工程根目录用 macOS 终端或 Git Bash 执行下列命令。

```sh
./gradlew -p launcher test jar
jar tf launcher/build/libs/launcher.jar
```

测试成功后，确认包内有 `launcher/Launcher.class`、`dev/tamboui/toolkit/app/ToolkitApp.class`、`dev/tamboui/backend/panama/PanamaBackend.class` 和 [MIT 许可](src/main/resources/META-INF/LICENSE-TamboUI.txt)。检查 `META-INF/services/` 中的 `dev.tamboui.terminal.BackendProvider` 和 `dev.tamboui.capability.CapabilityProvider`。合并 JAR 时如果遗漏服务描述，启动时可能找不到后端。升级时核对[上游许可](https://github.com/tamboui/tamboui/blob/v0.7.0/LICENSE)。

```sh
mkdir -p launcher/lib
cp launcher/build/libs/launcher.jar launcher/lib/launcher.jar
git status --short --untracked-files=all launcher
```

两平台共用同一个 `lib/launcher.jar`。与源码一起交付，保留脚本的 LF 和 Git 可执行位。构建目录、缓存和锁只留在本机。

## 从交付副本复核

在 Windows 11 x64 和 Apple Silicon Mac 各用一份路径含中文和空格的工程，从文件管理器打开脚本。检查方向键、中文显示、快速编译、输出翻页和退出后回显。用另一份同名工程确认操作只落在当前脚本所属目录。记录终端类型和实际结果。

实车下载的测试只核对参数，按[离线演练](../specs/20261229-student-gradle-launcher/test-plan.md#实车入口只做离线演练)在进程创建前拦截。不要在正常工作台上试按「下载」。
