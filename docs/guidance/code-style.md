# 代码可读性规则

按[软件设计](software-design.md)找出谁做决定，再让读者从调用处看懂这个决定。下文的名字和代码是示例，可直接在手头的代码上试读。

## 让名字和阅读顺序说明行为

用 Robert C. Martin [《Clean Code》](https://www.informit.com/store/clean-code-a-handbook-of-agile-software-craftsmanship-9780132350884)里关于意图命名和函数职责的思路，先说清这一步要做什么。如果一个名字得同时解释“读传感器、决定目标、更新灯效”，先看这几件事为什么要一起变。

### 目录、文件和类型

目录应让人找得到入口，文件名应让人猜得到职责。例如查电梯零点时，`ElevatorHoming` 比 `ElevatorHelper` 更容易定位。若归零只占现有机构里的一个方法，给方法取好名字就够了。

Java 包名用小写，公开类型用大驼峰，文件与公开类型同名。方法、参数和局部变量用小驼峰。其他目录、脚本与 Gradle 任务沿用各自的约定。保留框架、生成工具和公开契约要求的名称。

### 函数和方法

动作写出动词和对象。条件读起来像一个能回答“是”或“否”的问题。查询不应顺手推进计时、去抖或状态机。

试着找一个能区分两个名字的情况。电梯超时，`isFinished()` 可以为真，`succeeded()` 仍为假。电梯到位后又滑落，`succeeded()` 仍为真，`ready()` 已为假。如果都叫 `done()`，自动流程就可能误放行。

### 参数、变量和常量

选名字时，先找这一段里最容易拿错的两个值。下面是命名示例，按实际含义选词。

| 容易混淆的量 | 建议写法 | 读者能分清什么 |
| --- | --- | --- |
| 电梯的两个高度 | `targetHeightMeters`、`measuredHeightMeters` | 要去哪里、传感器读到了哪里 |
| 射手的两个转速 | `targetRpm`、`measuredRpm` | 想转多快、实际转多快 |
| 同一速度的两种表达 | `fieldVelocity`、`robotVelocity` | 沿场地坐标轴还是车体坐标轴 |
| 视觉的两个时刻 | `captureTime`、`receiveTime` | 相机曝光时刻、程序收到观测的时刻 |

物理量用普通数值传递且单位可能混淆时，写出单位。类型或上下文已经交代的内容可以省略。例如 `elevator.moveTo(targetHeightMeters)` 已经说清机构。短公式里坐标系明确的 `x`、`y` 可以保留，跨过坐标转换后要能看出基准变了。

长实参或复合条件让人停下来推算时，给有意义的中间结果取名。比如把转速误差与容差的比较写成 `atSpeed`，再读 `atSpeed && feederReady`。若右侧要调用方法，保留短路顺序，别把有副作用的操作提前。简单取值直接传，不给常量起临时别名。

## 方法、注释与边界

### 顺着执行顺序读

先写对外行为，再展开私有细节。扫一遍方法名、条件和调用，应该能顺着输入读到决定、输出和退出。长公式或分支挡住主流程时，提取能独立说清的步骤。只多一层转发时，试着[直接调用](software-design.md#选能解释当前需求的最小结构)。

借用 SonarSource 的 [Cognitive Complexity](https://www.sonarsource.com/resources/cognitive-complexity/) 找阅读困难。读到发速那一行，还得往上翻几层才能确定车能不能动？优先理顺这段逻辑。把分支藏进几个名字含糊的函数，读者仍要来回跳。项目不设复杂度分数门槛。

特殊情况已有结论时，试试 Fowler 的 [Replace Nested Conditional with Guard Clauses](https://refactoring.com/catalog/replaceNestedConditionalWithGuardClauses.html)。例如一项依赖精确定位的驾驶辅助，每次更新先处理失去定位的情形。

```java
if (!poseReliable) {
  drive.stop();
  return;
}

var robotVelocity = calculateVelocity(pose, target);
drive.runVelocity(robotVelocity);
```

这里 `return` 只结束本次调用。若任务还要退出，要核对外层命令怎样结束、记录原因和清理。处理一批视觉观测时，某一帧无效通常只需 `continue`，让后面的好帧继续参与融合。

避免把正常动作埋进多层嵌套或长串 `else if`。两个同等重要的选择，如场地坐标与车体坐标的速度换算，用 `if/else` 就很清楚。改写时保留原有优先级。

### 让失败和副作用看得见

- 加检查前，指出哪个输入会违反哪条假设。外部数据在边界校验，内部沿用已经成立的条件。设备断连、重启、禁用、定位失效和观测过期可能在运行中发生，保留相应保护。
- 结合《Clean Code》和 [Oracle Java 异常处理](https://docs.oracle.com/javase/tutorial/essential/exceptions/advantages.html)，把错误处理与正常流程分开，在能决定如何处理失败的地方捕获异常。例如读取相机标定文件失败，加载方可以记录文件名和原因，停用依赖这份标定的功能。若这里只能原样抛出，就交给能做决定的调用方。
- `try` 只包需要同一种处理的操作，[按类型捕获](https://dev.java/learn/language/annotations-exceptions/exceptions/catching-handling/)。别用一个 `catch (Exception)` 包住读取、解析和融合，否则计算错误也可能被报成文件读不到。
- 简单条件直接写 `if`。优先避免三目表达式，禁止把三目内联到实参、返回值、字符串拼接或另一层三目中。确需条件选值时，用有业务含义的变量接住结果。
- 每个 Java 文件在 `package` 前写 2–3 行中文，说明职责和边界。生成文件的说明写在模板中。复杂处解释原因，例如“接管判断保留原始推杆幅度，避免慢速档改变接管意图”。省去逐行翻译代码的注释。
- 类型统一在文件顶部 `import`。正文不用 `frc.robot.*`、`java.*` 等包全名引用类型。字符串里的配置键和日志字段照原契约保留。

## 格式与 lint

- `if`、`else`、`for`、`while` 和 `do` 的语句体都用花括号。即使只有一句 `return` 或 `continue`，也另起一行写在块里。
- 用空行区分准备输入、判断、执行和清理等业务步骤。说明这一步的注释跟着下方代码。同组检查、连续公式和同一结果的断言放在一起。

Java 用 Spotless 和 Google Java Format，统一两空格缩进、LF。IDE 使用 `config/format/java-google-style.xml` 中的 GoogleStyle。Python CLI 包装按 `pyproject.toml` 使用 Ruff。

```sh
./gradlew spotlessApply
./gradlew spotlessCheck
```

标准 `build` 包含 Spotless 和普通功能测试。当前格式器不会补齐花括号，也不能判断步骤边界。读代码时一并检查分段、职责、命名和注释，不追加自建扫描器。

格式参考 [WPILib Java 格式化指南](https://docs.wpilib.org/en/stable/docs/software/advanced-gradlerio/code-formatting.html)和 [WPILib Java Style Guide](https://github.com/wpilibsuite/styleguide/blob/main/javaguide.html)。中文注释和三目使用限制是本项目的约定。
