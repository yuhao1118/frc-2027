# 代码可读性规则

采用 WPILib 官方推荐的 Spotless + Google Java Format。formatter 负责空格、缩进和换行；代码职责、命名与复杂度仍由开发者维护。

## 格式与 lint

```sh
./gradlew spotlessApply
./gradlew spotlessCheck
```

Java 使用两空格缩进，统一 LF；IDE 使用 `config/format/java-google-style.xml` 中的 GoogleStyle。职责、命名、分块和注释由编写与评审落实，不追加自建扫描器。Python CLI 包装按 `pyproject.toml` 使用 Ruff。

## 让名字和阅读顺序说明行为

文件和包的职责按[软件设计](software-design.md)选择。文件内优先让读者先看到它提供的行为，再按调用顺序展开细节。把同一阶段的私有方法放在一起，按“开始、每周期、完成或取消”组织有生命周期的命令。

- 新目录先看同级先例。Java 源目录和包目录用小写，沿用 `main`、`test`、`robotstate`、`pathplanning` 的写法。优先用队员会搜索的业务词。Java 类名继续用大驼峰，Gradle 任务名沿用既有接口。其他目录遵循各自约定，保留第三方和生成工具要求的名称。
- 类型名用团队已有的领域词。看到 `Helper`、`Manager` 或 `Utils` 时，试着说出它具体做的决定。若只负责解算，`ShotSolver` 更容易定位。如果负责多件无关的事，先检查职责。
- 方法名说明动作和副作用。查询不推进状态。比如 `succeeded()` 回答一次请求是否成功，`ready()` 回答现在能否继续，`withdraw()` 主动撤回请求。
- 变量和参数让人看出物理意义。容易混淆时写出单位、参考系和时刻，例如 `captureTime`、`flightTimeSeconds`。沿用已有 API 和类型已经表达的信息。

把名字放回队员会问的问题里读。例如“沿线辅助时，驾驶员横推摇杆，谁决定退出辅助？”

- **目录和文件**。在 [commands/drive/AssistDriveAlongLine.java](../../src/main/java/frc/robot/commands/drive/AssistDriveAlongLine.java) 找沿线辅助的退出逻辑。若取名为 `InputHelper.java`，队员只能猜它和输入有关。
- **函数**。读到 `DriveCommands.lateralOverride(...)`，能看出这里检查驾驶员接管。调用方根据结果记录 `MANUAL_OVERRIDE` 并结束本次输入处理。若叫 `checkInput()`，就很难和检查手柄数据是否有效区分开。
- **变量和参数**。假设要同时用到横向推杆量和横向位置误差，可以分别叫 `lateralStickInput` 和 `lateralErrorMeters`。前者表达驾驶员意图，后者表示车偏了多少米。只写 `y` 或 `value` 容易把两者用反。

读者从上下文已经能看懂时，保留短名。比如 `elevator.moveTo(targetHeightMeters)` 里，参数名无需再写一遍机构名。

## 方法、注释与边界

- 方法围绕一个职责命名。长流程按输入、转换、状态推进和输出分块；复杂算法的阶段抽成有意义的方法，用空行分隔。
- 每个 Java 文件在 package 前写 2–3 行中文说明，交代职责与边界。生成文件的说明写在生成模板中。
- 类型引用统一放在顶层 import；正文不使用 `frc.robot.*`、`java.*` 等包全名。字符串中的配置键、日志字段不受此限制。
- 中间结果只有表达业务含义、坐标系、单位或复用价值时才独立命名；不用临时变量转抄已有常量，避免 `ex`、`c` 等无法说明用途的业务变量。
- 复杂处写简短中文注释，解释时间对齐、坐标系、生命周期或算法依据；不重复逐行翻译代码。
- 外部配置、设备输入和文件解析集中在边界。内部使用已经成立的类型与不变量，删除逐层重复的 null/长度/类型防御。
- 真实变化点用策略、工厂、组合或状态表示；普通业务条件保持清楚的判定，避免为了消除 if 而新增无意义的类层级。
- 优先避免三目表达式。不得把三目内联到参数、return、字符串拼接或另一个三目中；确需条件选值时先取得有含义的命名变量。
- 未知身份、禁用、断连、重启、时效和外部观测合法性是设备/数据边界，不因减少分支而删除。

官方依据：[WPILib Java 格式化指南](https://docs.wpilib.org/en/stable/docs/software/advanced-gradlerio/code-formatting.html)、
[WPILib Java Style Guide](https://github.com/wpilibsuite/styleguide/blob/main/javaguide.html)。
中文注释、方法职责和三目使用约束是本项目的编写规则；标准 `build` 执行 Spotless 与普通功能测试。
