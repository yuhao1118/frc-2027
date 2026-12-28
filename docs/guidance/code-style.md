# 代码可读性规则

队员在场边排查“电梯已经到过目标，为什么自动还不能返程？”时，应该能从调用处看懂程序在等什么、什么情况会停下。先按[软件设计](software-design.md)确定谁负责，再用名字和代码顺序表达这个决定。

## 让名字和阅读顺序说明行为

先用队员熟悉的话说出意图，再选项目已有的英文词。把名字放回目录、调用或条件里读。读者能分清相邻的两件事，名字就够具体了。

### 目录、文件和类型

目录说清到哪里找，文件说清打开后能找到什么。看一下同级名字，想想队员会用什么词搜索。

- [commands/drive](../../src/main/java/frc/robot/commands/drive/) 下，`AssistDriveAlongLine.java` 表达沿线辅助，`DirectDriveToPose.java` 表达直接驶向目标位姿。若只看到 `DriveHelper`，读者还得打开文件才知道哪一个允许驾驶员控制前进。
- [整车驾驶场景](../../src/simtest/java/frc/robot/drive/) 里，`DriveScenario` 安排手柄操作，`DriveChecks` 检查这次日志。改推杆步骤和改通过条件各有入口。新文件沿用同类角色，先确认它确实承担这个职责。
- 遇到 `Manager`、`Helper`、`Utils`，试着把后缀换成它负责的动作或对象。如果只能列出一串无关的事，先检查分工。保留已有公开接口、框架和生成工具要求的名称。

Java 源目录和包目录用小写，如 `robotstate`、`pathplanning`。公开类型用大驼峰，文件与公开类型同名。方法、参数和局部变量用小驼峰。其他目录、脚本与 Gradle 任务沿用各自的约定。

### 函数和方法

调用方最需要知道两件事。调用会改变什么？返回值能证明什么？动作写出动词和对象，条件读起来像一个能回答“是”或“否”的问题。查询不能顺手推进计时、去抖或状态机。

以[电梯请求 Action](../../src/main/java/frc/robot/superstructure/Superstructure.java) 为例，下面几个名字决定了调用方可以做什么。

| 调用 | 能告诉读者什么 |
| --- | --- |
| `lift.isFinished()` | 这次请求已经结束，可能失败 |
| `lift.succeeded()` | 这次请求曾经成功，之后电梯可能离开了目标 |
| `lift.ready()` | 现在仍满足继续的条件。请求被替换或电梯离开目标都会影响它 |
| `lift.blockedBy()` | 当前受什么条件阻挡 |
| `lift.withdraw()` | 尝试撤回这次请求，可能改变状态 |

若统一写成 `checkLift()` 或 `done()`，最容易在自动衔接时用错。给新方法命名时，试着举出一个能把两个候选名字区分开的情况。比如“曾经成功，随后被替换”就能区分 `succeeded()` 和 `ready()`。

### 参数、变量和常量

选名字时，先找这一段里最容易拿错的两个值。下面是命名示例，按实际含义选词。

| 容易混淆的量 | 建议写法 | 读者能分清什么 |
| --- | --- | --- |
| 电梯的两个高度 | `targetHeightMeters`、`measuredHeightMeters` | 要去哪里、传感器读到了哪里 |
| 沿线辅助的两个横向量 | `lateralStickInput`、`lateralErrorMeters` | 驾驶员推了多少、车偏了多少米 |
| 同一速度的两种表达 | `fieldVelocity`、`robotVelocity` | 沿场地坐标轴还是车体坐标轴 |
| 视觉的两个时刻 | `captureTime`、`receiveTime` | 相机曝光时刻、程序收到观测的时刻 |

物理量用普通数值传递且单位可能混淆时，写出单位。类型或上下文已经交代的内容可以省略。例如 `elevator.moveTo(targetHeightMeters)` 已经说清机构。短公式里坐标系明确的 `x`、`y` 可以保留，跨过坐标转换后要能看出基准变了。

中间变量用来解释业务含义、标明转换结果或复用计算。不要给常量起临时别名。看到 `value`、`flag`、`ex` 或 `c` 时，把它代入使用处试读，若还要回头找赋值才能理解条件，就换成具体含义。

## 方法、注释与边界

### 顺着执行顺序读

先让读者看到对外行为，再展开私有细节。命令按开始、每周期、完成或取消来读。方法里把同一步的计算放在一起，用空行隔开不同阶段。长公式或分支挡住主流程时，把能独立说清的步骤提成方法。只有一行转发、名字又没增加信息时，优先直接调用。

[单点](../../src/main/java/frc/robot/commands/drive/PathfindToPose.java)和[多点](../../src/main/java/frc/robot/commands/drive/PathfindThroughPoses.java)都要等轨迹。在[共用的等待循环](../../src/main/java/frc/robot/commands/drive/DriveCommands.java)里，先停车让出调度，再检查是否允许继续。`advancePlanning` 可能接门、提交下一次搜索或建轨。只有拿到 `TrajectorySegment` 才能开始跟随。

```java
while (true) {
  drive.stop();
  cycle.yield();

  if (!canContinue.getAsBoolean()) {
    return null;
  }

  var result = planner.advancePlanning(state.getPose(), state.getVelocity());

  if (result instanceof TrajectorySegment trajectory) {
    return trajectory;
  }
  if (result == PlanningStatus.FAILED) {
    recordExit("FAULT");
    return null;
  }
}
```

生命周期可以重复写明。决定能不能继续的规则应有明确归属。两条命令都用 [MotionChecks](../../src/main/java/frc/robot/pathplanning/execution/MotionChecks.java) 核对等待时限、实际移动和参考线。接管只看单点命令，停止后续段只看多点命令。

### 让失败和副作用看得见

- 检查外部配置、设备输入和文件格式时，在进入程序的边界处理一次。内部沿用已经成立的类型和条件，避免每层重复检查空值、长度和类型。
- 断连、重启、禁用、身份未知和观测过期随运行变化。保留相应检查，写清失败后本次输出、状态和退出由谁处理。提前返回前，确认需要的停车或清理仍会执行。
- 简单条件直接写 `if`。优先避免三目表达式，禁止把三目内联到实参、返回值、字符串拼接或另一层三目中。确需条件选值时，用有业务含义的变量接住结果。
- 每个 Java 文件在 `package` 前写 2–3 行中文，说明职责和边界。生成文件的说明写在模板中。复杂处解释原因，例如“接管判断保留原始推杆幅度，避免慢速档改变接管意图”。省去逐行翻译代码的注释。
- 类型统一在文件顶部 `import`。正文不用 `frc.robot.*`、`java.*` 等包全名引用类型。字符串里的配置键和日志字段照原契约保留。

## 格式与 lint

- `if`、`else`、`for`、`while` 和 `do` 的语句体都用花括号。即使只有一句 `return` 或 `continue`，也另起一行写在块里。
- 局部变量声明和紧随其后的判断、循环之间空一行。换到下一步操作时空一行，说明这一步的注释跟着下方代码。同组检查、连续公式和同一结果的断言放在一起。

Java 用 Spotless 和 Google Java Format，统一两空格缩进、LF。IDE 使用 `config/format/java-google-style.xml` 中的 GoogleStyle。Python CLI 包装按 `pyproject.toml` 使用 Ruff。

```sh
./gradlew spotlessApply
./gradlew spotlessCheck
```

标准 `build` 包含 Spotless 和普通功能测试。当前格式器不会补齐花括号，也不能判断步骤边界。读代码时一并检查分段、职责、命名和注释，不追加自建扫描器。

参考 [WPILib Java 格式化指南](https://docs.wpilib.org/en/stable/docs/software/advanced-gradlerio/code-formatting.html)和 [WPILib Java Style Guide](https://github.com/wpilibsuite/styleguide/blob/main/javaguide.html)。中文注释、方法职责和三目使用限制是本项目的约定。
