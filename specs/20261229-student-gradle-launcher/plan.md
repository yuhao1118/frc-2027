# 终端工作台的目录和调用链

[学生操作和草图](spec.md) · [调研](research.md) · [验收](test-plan.md)

## 预计改动

学生只打开 `Launcher.sh`，终端用现有 WPILib JDK 25 运行。TamboUI Toolkit 0.7.0 和 Panama 终端后端只属于启动器，根工程与 CI 不需要解析它。文件和职责如下。`+` 新增，`~` 修改，`·` 本地生成。

```text
frc-2027/
├─ + Launcher.sh                  唯一双击入口，定位工程和 JDK，恢复终端
├─ ~ .gitattributes               脚本固定 LF
├─ + launcher/
│  ├─ lib/launcher.jar            维护者交付的通用包，含 TamboUI 和许可
│  ├─ README.md                   维护者打包、更新和双平台核对
│  ├─ settings.gradle             独立 Gradle 构建边界
│  ├─ build.gradle                固定依赖、编译、测试、打包
│  ├─ .gitignore / .gitattributes 只放行正式 JAR，按二进制处理
│  ├─ src/main/java/launcher/
│  │  ├─ Launcher.java            输入事件、焦点、页面选择、任务状态
│  │  ├─ Screen.java              用 Toolkit 组合页面、控件和日志视口
│  │  └─ Gradle.java              查询、参数生成、调用 Wrapper、收输出和停止
│  ├─ src/main/resources/META-INF/
│  │  └─ LICENSE-TamboUI.txt       随包保留上游 MIT 许可
│  ├─ src/test/java/launcher/
│  │  └─ GradleTest.java          断言参数列表，不创建真实部署进程
│  ├─ query/
│  │  ├─ options.gradle           仅查询时注册 :launcherInfo
│  │  └─ LaunchOptions.java       在工程类路径读取版型和队号常量
│  ├─ · build/ 和 .gradle/        独立构建的中间产物
│  └─ · .launcher.lock            同一工作区防止重复启动
├─ ~ build.gradle                 共用现有场地文件检查，Spotless 纳入上述 Java
├─ ~ README.md                    学生入口、练车、坐标和现场注意事项
└─ ~ docs/guidance/workspace-setup.md  文件关联、终端、缺工具时的处理
```

沿用根 Wrapper。根 `settings.gradle` 不 include 启动器，不改机器人源码集、`simulation/`、CLI 任务或 CI 作业。原有 Spotless 只多扫 `launcher/src/**/*.java` 和 `launcher/query/*.java`，不编译这些文件。机器人包、日志和 `build/run/<world>` 仍由原任务管理。

## 从双击到 Wrapper

```text
Launcher.sh → WPILib JDK 25 → lib/launcher.jar → TamboUI 连接当前终端
      Launcher 处理学生输入 → Screen 显示参数和当前焦点
      Gradle 根据动作生成参数列表 → 工程根目录的 gradlew 或 gradlew.bat
      Wrapper 输出和退出码 → Launcher 更新状态 → Toolkit 刷新变化的内容
```

1. **先定位再运行。** 脚本以自身所在目录为工程根，检查工程标记、Wrapper、Wrapper JAR、属性文件及正式启动器包。无效时留在终端提示，绝不从当前目录或其他克隆兜底。`.sh` 保留 Git 执行位和 LF。两端的文件关联及替代打开方式见[调研](research.md#为什么只留一个脚本)。无交互终端时明确提示，不静默进入不可操作的文本模式。
2. **选择 JDK。** 依[工程偏好](../../.wpilib/wpilib_preferences.json)的 `projectYear` 和 [settings.gradle](../../settings.gradle) 查找 `~/.wpilib/<projectYear>/jdk` 或 `%PUBLIC%/wpilib/<projectYear>/jdk`，再看 JAVA_HOME 和 PATH。核对 JDK 25、javac 和架构。Windows 处理 Git Bash 路径，Mac 兼顾 Homebrew 和 CMake.app。只影响脚本及其子进程。启动 `java --enable-native-access=ALL-UNNAMED -jar launcher/lib/launcher.jar`。脚本保存并恢复终端设置。
3. **先画界面。** 用 TamboUI Toolkit 管理终端生命周期、事件分发、组件布局和差异刷新。保留原有左右切换、上下移焦、窄屏导航、反色选项与折叠日志。工作区文件锁防止重复启动。查询在后台运行，主线程处理输入与渲染，按内容或尺寸变化刷新。数值编辑期间数字、负号和小数点只用于输入，回车结束本格，Esc 取消编辑。可用时支持鼠标点选。尺寸不足时让表单跟随焦点滚动，保留状态栏和操作提示。
4. **一次一个任务。** `Row` 直接使用 `gui`、`ds` 等稳定取值，`Screen` 将它们显示为学生熟悉的名称。按键先处理退出和编辑，再区分日志、动作与空闲表单。 编译、仿真、下载分别从当前有效选项生成新的参数列表。预览和启动共用这个结果。只允许固定任务、已查询的标识与格式化数值，不接收命令字符串。`ProcessBuilder` 工作目录设为工程根。Mac 执行 `./gradlew`，Windows 用 `cmd.exe /d /c gradlew.bat`，路径不拼到命令里。移除子进程环境的 `AKIT_LOG_PATH` 和 `HALSIM_EXTENSIONS`。不排队，不自动重试。
5. **输出和结束。** 后台持续读取合并的标准输出和错误流。保留命令、首错、退出码和有界尾部，截断时标明。`TextAreaState` 按终端列宽确定显示行，`RichTextArea` 管理可见范围、翻页和滚到底部。只在原本位于底部时跟随新输出，复制直接取原文。首错给出文件行号或缺失工具。查询或编译失败时可重试。手动仿真还要看到 WPILib 启动完成消息。若机器人构造失败，即便 Gradle 返回 0 也显示「仿真未启动」和原始异常信息。释放锁、恢复光标和终端。

| 动作 | Wrapper 参数示例，统一加 `--console=plain` |
| --- | --- |
| 快速编译 | `:compileJava` |
| 构建与测试 | `build` |
| SimGUI | `--no-daemon :run -PsimInput=gui -Pworld=practice` |
| FIRST Driver Station | `--no-daemon :run -PsimInput=ds -Pworld=2025` |
| 实车下载 | `:deploy -PteamNumber=6766 -Pworld=2026` |

### 按下回车后

1. `Launcher.handleKey()` 在编辑数值时只确认输入。其余情况由 `activate()` 判断当前能做什么。正在仿真时，操作按钮只停止仿真。空闲时，预览和执行都从 `selection()` 取得命令。
2. `Gradle` 负责启动 Wrapper、读取输出并判定结果。例如仿真要等到 WPILib 的启动完成消息，单凭退出码 0 无法确认机器人创建成功。
3. `Launcher` 在 Toolkit 渲染线程收到结束信号，调用 `finishJob()` 处理结果。界面在预览、运行、结果三种状态间切换。下载结束后焦点移回队号，再接收下一次输入，长按回车不会重复提交。
4. `Screen` 按标题、表单、输出和按键提示的顺序绘制。任务状态由 `Launcher` 提供，屏幕无需读取进程和工程配置。

## 选项从哪来

只在查询时用 `./gradlew --console=plain -I launcher/query/options.gradle :launcherInfo`。用依赖 `:classes` 的 JavaExec 在 `sourceSets.main.runtimeClasspath` 上按源码执行 `LaunchOptions.java`。交互界面始终在外层 JVM。查询只输出带前缀的选项行和诊断，不写配置。退出成功且数据完整才启用相应动作，查询失败清掉旧选项，保留独立的编译和重查入口。

| 数据 | 现有决定处与使用方式 |
| --- | --- |
| 场地 | [根构建](../../build.gradle)把原有文件校验提成同一处判断，既校验 `world` 也筛选 [fieldmap](../../src/main/fieldmap/) 的直接子目录。把候选和生效的 `world` 交给查询。逐个调用 [FieldDefinition.forWorld](../../src/main/java/frc/robot/field/FieldDefinition.java)，不识别的候选排除并说明原因。默认值失效不静默换场。界面只把 `practice` 显示为「综合训练场」，年份直接显示 |
| 队号 | 查询读取 GradleRIO 当前 SystemCore 目标的 `team` 和 `debug.get()`。候选来自 [Constants](../../src/main/java/frc/robot/Constants.java) 的 `TEAM_COMBAT_A`、`TEAM_COMBAT_B` 编译期常量，只输出数字，既不读取 `MODE` 也不启动 HAL。默认选中生效队号。目标缺失、多目标或调试模式时提示原因，未知队号不擅自换车 |
| 车型 | 不输出该字段。实车程序在 `Constants.resolveMode()` 中读取控制器本机队号，下载目标不会覆写它。仿真按 [simtest.gradle](../../gradle/simtest.gradle) 固定装配，保留现状 |

**下次换季**沿用[已有换季步骤](../../src/main/deploy/README.md#动态寻路和地图)，包括年度地图、WPILib 版型、仿真几何及测试。查询能识别地图与版型，几何是否完整仍由年度 SIM 验证。**下次加车**要先在仿真工程中实现真实的车型选择、兼容场地与唯一服务装配，再由同一查询返回可选车型和对应启动参数。面板只渲染有效选择，不再登记车型。只新增目录不会自动支持新车。

## 手动仿真参数

两种输入共用同一份编辑状态。每次先生成 `:run` 基础参数，再按下表追加。高级数值留空、开关选「默认」时不发参数，界面不维护一组出厂值。恢复默认清除所有高级覆盖，折叠只改变显示。未传值仍可能受用户 Gradle 属性或 JVM 设置影响。从 Gradle 只查询已生效的外部覆盖项名称并提示，遇到继承的专项参数或年度场地残留梁高，提示清除冲突，不覆盖用户文件。

| 界面项 | 参数及输入边界 |
| --- | --- |
| 初始位置 | 场地默认不传。自定义要求三格完整，X、Y 为米，朝向为度，均为有限数。拼成一个 `-Dfrc.sim.pose=5,4,90`。切回默认不发空串。换场保留明确填写的坐标，摆位是否合法由新场地检查 |
| 抓地倍率 | `-PwheelGrip=0.8`，范围 (0, 1] |
| 轮胎磨损 | `-PwheelWearMm=3`，半径减少量，范围 [0, 5] mm |
| 新轮梁高 | `-PframeClearanceMm=44.45`，单位 mm，仅 `practice`，必须大于磨损量。切到年度场地清空并隐藏，构造命令也按适用场地筛选 |
| 电池模型 | `-Pbattery=agm` 或 `-Pbattery=wpilib` |
| 相机视频流 | `-Dfrc.sim.vision.streams=true` 或 `false`，只影响视频流 |
| 随机种子 | `-Dfrc.sim.seed=42`，有符号 64 位十进制整数，使用 `Long.parseLong`，不经浮点转换 |

格式错误在提交前说明原因。抓地、磨损、梁高的范围和组合只由 [WorldOptions](../../simulation/robots/combat-a/java/combata/world/WorldOptions.java) 检查，摆位交给既有场地和碰撞检查。`scenario`、`condition`、`loadTiming`、`externalRunConfiguration` 不属于手动驾驶。命令不含任意附加参数。初始位置、仿真场地和高级设置不会被编译或下载动作读取。

## 停止与下载

- 启动仿真前遇到 5810 占用只报冲突。确认应用启动后才显示运行中，加载 DS 扩展不代表手柄已连。正常关 SimGUI 等 Wrapper 返回。选「停止仿真」或仿真中收到 Ctrl+C 时只取消本次仿真，等待本次进程退出并确认端口释放。`--no-daemon` 仍可能有一次性 Daemon。记录可归属的客户端、子进程和端口，Windows 区分 cmd 和 Java。无法证明停止时提示残留，禁止盲目重启，不全局结束 Java、Gradle 或 DS。
- 下载页只按当前工程确认的队号和独立场地构造 `:deploy`，既不传 `debugMode` 也不带车型和仿真项。焦点初始在队号。用上下键移到「下载」。在队号或场地上按回车保持焦点，避免连按时意外下载。按一次「下载」立即锁定，后续输入不追加执行。下载期间无停止或退出快捷键。强关终端或连接中断不能保证清理或回滚，结果未知时由人核查，永不自动重试。

## 维护者如何交付

维护者在根目录执行 `./gradlew -p launcher test jar`，以标准 Java 插件合入固定版本的 TamboUI 依赖，保留后端服务描述、许可和主类清单。只将核对过的成品从 `launcher/build/libs/` 更新到 `launcher/lib/launcher.jar`。仅对正式包加 Git 例外，避免随手双击 JAR。两平台复用同一份包，修改启动器源码后应重建并核对。单独改样式只动 Screen，改命令组装时复核 Gradle 及测试。年度场地配置符合既有入口时无需重发 JAR。用[验收计划](test-plan.md)验证双平台，再按授权范围交付。
