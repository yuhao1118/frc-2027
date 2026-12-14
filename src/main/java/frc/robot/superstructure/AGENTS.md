# 上层流程规则

本文件是 `superstructure/` 的模块规则：上层流程由哪些文件组成、状态和转移怎么写、每周期怎么运行。机构的规则见[子系统 AGENTS](../subsystems/AGENTS.md)，写法见代码模板（[机构](../../../../../../docs/reference/templates/Mechanism.java.template) · [根图](../../../../../../docs/reference/templates/RootGraph.java.template)）。

## 组件表

| 角色 | 文件 | 数量 | 职责 |
| --- | --- | --- | --- |
| 根图 | `Superstructure.java` | 1，必选 | 持有机构和请求上下文；`buildRootGraph()` 里写出全部状态和转移；状态命令的模板、停止状态、故障转移和日志 |
| 请求上下文 | `XxxContext.java` | 每类请求 1 个 | 待处理的请求和正在执行的请求 |
| 数值 | `XxxConstants.java` | 1，必选 | 只放数据 |
| 模块规则 | `AGENTS.md` | 1，必选 | 本文件 |

不在这张表里的角色不新增文件；确需新增时，先修改本表和[上层流程模板说明](../../../../../../docs/reference/superstructure-template.md)。目录里的现有文件按上表的角色命名，写法以它们为例。换成其他机构时，改根图里持有的机构、状态命令模板里读取的查询，以及 `buildRootGraph()` 里的状态和转移。

## 怎么写

直接使用 WPILib 的状态机，不为状态另建枚举或映射表。状态的标识就是 `machine.addState(...)` 返回的 `State` 对象。

1. **状态**：`machine.addState(命令)`，命令由 `waiting(...)` 或 `moving(...)` 这类模板方法生成，状态名直接写在命令名里。
2. **转移**：紧跟在状态后面声明，用 `state.switchTo(目标).whenComplete()` 或 `.when(条件)`。目标可以是一个 `Supplier<State>`，在转移发生时才读取。
3. **故障**：只写一条，`machine.switchFromAny(除停止状态外的全部状态).to(stopped).when(() -> faulted)`。全局转移先声明，同一周期内多条转移同时成立时先声明的生效。
4. **请求**：只保存在上下文里，转移条件和完成条件读取上下文。

所有状态的命令共用一个模板，每周期按固定顺序运行：

1. 测量：推进复位，检查断连、复位超时和运动超时，读到位结果。
2. 判断这个状态的完成条件。
3. 写目标。目标在机构复位完成后才锁定，之前读数不可信。

检测到故障时，命令在当周期零输出并停下，根图随即转入停止状态。等待请求的状态保持位置，不算运动，不检查运动超时。

## 常量放在哪里

见[上层流程模板说明](../../../../../../docs/reference/superstructure-template.md)的“常量放在哪里”。

## 怎么改

| 要做的事 | 改哪里 |
| --- | --- |
| 加一个状态 | `buildRootGraph()` 里加一行 `addState` 和它的转移；`switchFromAny` 的状态列表里加上它 |
| 改某个状态的目标 | 改声明这个状态时传入的目标 |
| 改某个状态的转移或完成条件 | 改紧跟在这个状态后面的转移，或它的完成条件 |
| 加一类请求 | 新增或修改请求上下文，在 `buildRootGraph()` 里加对应的动作状态和转移 |
| 加一个数值 | 按它描述的对象放：机构自己的参数进机构的 Config，姿态和互锁进 `XxxConstants`，场地和赛题的进 `field/` 或赛题常量 |

## 验证

- 普通测试：`./gradlew spotlessCheck build`。
- 行为不变的重构：用同一批源日志回放，`scripts/wpilog_query.py replay-compare` 的结果与重构前相同。
- 改了流程：跑[标准场景](../../../../../../docs/reference/verification-scenarios.md)，核对状态序列和机构的位置。
