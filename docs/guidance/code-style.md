# 代码可读性规则

采用 WPILib 官方推荐的 Spotless + Google Java Format。formatter 负责空格、缩进和换行；代码职责、命名与复杂度仍由开发者维护。

## 格式与 lint

```sh
./gradlew spotlessApply
./gradlew spotlessCheck checkstyleMain checkstyleTest
```

Java 使用两空格缩进，统一 LF；IDE 使用 `config/format/java-google-style.xml` 中的 GoogleStyle。Checkstyle 检查明确花括号、一行一语句、独立变量声明、空 catch，以及生产方法长度。Python 工具按 `pyproject.toml` 使用 Ruff。

## 人可读的结构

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
方法长度、中文注释和三目使用约束是本项目的追加规则。
`build` 还执行 `verifyJavaStyle`，检查包括生成源在内的文件说明和正文包全名。
