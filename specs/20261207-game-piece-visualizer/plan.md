# 实施计划

## 技术设计

### 职责与线程边界

`GamePieceVisualizer` 是纯计算/输出层，不是 Subsystem，不进 `beforeScheduler` 输入阶段。在 `afterScheduler` 末端 `RobotVisualizer.update()` 之后调用，只读本周期已 `processInputs` 的快照和 `drive::getPose`。REPLAY 同路径从恢复输入重算，不运行 Sim IO。

与 `RobotVisualizer` 的关键差异：`RobotVisualizer` 发布 robot-relative `Pose3d[]`（AS base 位姿做父变换，不读定位）；`GamePieceVisualizer` 发布 field-relative `Pose3d[]`（道具是场地坐标，必须由 Java 侧用 `drive::getPose` 做 robot→field 变换）。

### 数据流

| 阶段 | 谁处理 | 干了什么 | 效果/结果 |
| --- | --- | --- | --- |
| SimIO updateInputs | 机构 SimIO | 简化逻辑产生道具状态/有无/局部位姿 | `@AutoLog` inputs 记录原始示意快照 |
| processInputs | Logger | 记录/恢复机构物理状态 + 道具快照 | REPLAY 从源日志恢复相同输入 |
| Source suppliers | 装配层 + SimIO | anchor 从已记录机构输入算挂点位姿（复用 RobotVisualizer 几何）；localPieces 从已记录 SimIO 状态算局部位姿 | 得到 robotRelativeAnchor 和 localPieces |
| GamePieceVisualizer.update | visualizer | 读 `drive::getPose`，按公式 `fieldRobot × robotAnchor × localPiece` 变换，按 key 拼接发布 | `Logger.recordOutput("GamePieces/<key>", Pose3d[])` |
| AS 显示 | AdvantageScope | 在 Poses 区域拖入 `GamePieces/<key>` field-relative Pose3d[] 字段，点字段左侧 Edit field configuration，类型选 Game Piece，再在同一菜单顶部选 Variant 名称 | 用户手动拖字段并选 Variant 显示道具 |

REPLAY 不运行 SimIO：Logger 恢复源日志记录的输入，supplier 产出相同位姿；`drive::getPose` 从恢复输入重算定位；visualizer 产出与 SIM 一致的输出。

### Source record 与挂点组合

Source 内嵌在 `GamePieceVisualizer.java` 中（单文件，不新建 `GamePieceSource.java`）。三个字段：

- `key`：日志分组标识，纯字符串，不匹配 AS 模型名
- `robotRelativeAnchor`：机构挂点在机器人坐标系下的位姿。由装配层提供 supplier，从已 `processInputs` 的机构输入算（复用 `RobotVisualizer` 的 `ELEVATOR_MOUNT`/`ARM_OFFSET` 等几何或适配函数），不按 GLB component 数组索引耦合，不复制模型轴校正。ArmIOSim 不读 Elevator 或 Drive——anchor supplier 由装配层组合多机构输入
- `localPieces`：道具在挂点坐标系下的局部位姿快照。由 SimIO 简化逻辑产生，经 `@AutoLog` inputs 记录恢复

挂点组合：`fieldPiece = fieldRobot × robotAnchor × localPiece`。robot→field 只乘一次（`fieldRobot = new Pose3d(drive.getPose())`）。anchor 把局部帧提到机器人帧，visualizer 再做一次 robot→field。SimIO 只需知道自己的局部帧，不需要知道整车挂点。

### 拟议接口（代码）

以下为实施接口，标明实际签名；`Transform3d(Translation3d, Rotation3d)` 和 `Pose3d(Pose2d)` 为 WPILib 已知签名。`new Transform3d(Pose3d)` 单参数构造未成立，不使用。

实际实现与拟议一致，额外提取包内 `computeFieldPieces()` 供单元测试观察真实 production 计算输出（与 `RobotVisualizer.computeComponents` 同一模式）。`computeIfAbsent` 保证已注册 key 即使 localPieces 全空也在结果中（发空数组清残影），无需单独 `allKeys` 集合。

```java
// visualization/GamePieceVisualizer.java（单文件，内嵌 Source record）
package frc.robot.visualization;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

public final class GamePieceVisualizer {

  public record Source(
      String key,
      Supplier<Pose3d> robotRelativeAnchor,
      Supplier<Pose3d[]> localPieces) {}

  private final List<Source> sources;
  private final Supplier<Pose2d> robotPoseSupplier;

  public GamePieceVisualizer(List<Source> sources, Supplier<Pose2d> robotPoseSupplier) {
    this.sources = List.copyOf(sources);
    this.robotPoseSupplier = robotPoseSupplier;
  }

  public void update() {
    if (sources.isEmpty()) {
      return;
    }
    for (var entry : computeFieldPieces().entrySet()) {
      Logger.recordOutput("GamePieces/" + entry.getKey(), entry.getValue().toArray(new Pose3d[0]));
    }
  }

  Map<String, List<Pose3d>> computeFieldPieces() {
    Pose3d fieldRobot = new Pose3d(robotPoseSupplier.get());
    var byKey = new LinkedHashMap<String, List<Pose3d>>();
    for (var source : sources) {
      byKey.computeIfAbsent(source.key(), k -> new ArrayList<>());
      Pose3d anchor = source.robotRelativeAnchor().get();
      Transform3d toAnchor = new Transform3d(anchor.getTranslation(), anchor.getRotation());
      for (var piece : source.localPieces().get()) {
        Transform3d toPiece = new Transform3d(piece.getTranslation(), piece.getRotation());
        byKey.get(source.key()).add(fieldRobot.transformBy(toAnchor).transformBy(toPiece));
      }
    }
    return byKey;
  }
}
```

### RobotContainer 集成

在 `RobotContainer` 构造时：

1. 创建 source 列表（v1 为空列表；后续 IntakeIOSim 合入后由 Intake Assembly 提供 source）。
2. 创建 `GamePieceVisualizer`：`new GamePieceVisualizer(sources, drive::getPose)`。`drive::getPose` 返回 `localization.current().pose()`，已核实；不使用不存在的 `fusedPose()`。
3. 在 `afterScheduler()` 末端、`visualizer.update()` 之后调用 `gamePieceVisualizer.update()`。
4. 两个构造器（实车装配 + 测试构造器）同步加 `GamePieceVisualizer` 字段或保持空 source 列表。

### 未来 IntakeIOSim 适配指引

- Intake Assembly/Subsystem 暴露 `gamePieceSource()` 方法，返回 `Source`。
- anchor supplier：从 Intake 已记录的 pivot 角度等输入算挂点位姿（复用 RobotVisualizer 几何模式）。
- localPieces supplier：linebreak 被遮挡 → 返回辊筒处 `Pose3d`；否则返回空数组。或用简化逻辑（运行一小段后凭空判定捕获）。
- RobotContainer 调用 `intake.gamePieceSource()` 并加入 source 列表。
- Source 在所有模式（SIM/REPLAY）均存在；REPLAY 由 Logger 恢复输入，supplier 产出相同结果。
- 不在 visualizer 侧做去重或所有权仲裁——handoff 时仅一个机构 source 返回道具位姿，由机构流程保证。

### 文档同步

批准当前 spec 即涵盖以下文档改动，无需额外授权：

- `docs/reference/logging.md`：添加 `GamePieces/<key>` 日志路径说明（field-relative `Pose3d[]`，空数组清残影）
- `docs/reference/coordinates-config.md`：添加道具坐标约定（挂点局部帧 → 机器人帧 → 场地帧，只乘一次）
- `dashboards/advantagescope/README.md`：添加 GamePieces 字段配置说明（在 Poses 区域拖入 `GamePieces/<key>` 字段，点字段左侧 Edit field configuration，类型选 Game Piece，再在同一菜单顶部选 Variant 名称，如 2025 field 选 Coral/Algae）
- `AGENTS.md` 或 `docs/reference/module-template.md`：添加一行条件导航，使未来 SimIO 开发能命中通用文件/约定

### 风险

| 风险 | 影响 | 缓解 |
| --- | --- | --- |
| AS 道具模型在某 field 缺失 | AS 无法显示道具模型 | 已核实官方 field 自带 2023–2026 道具模型；按年切换 field 验证 |
| 1778 分支未合入 | 无真实 source 验证 | v1 用受控 fixture；adapter 待合入后适配 |
| source supplier 异常 | visualizer 崩溃 | supplier 是边界，输入合法则不抛；不做内部防御 |
| Logger 静态单例不能在同 JVM 重启 | SIM 记录与 REPLAY 恢复不能共用 JUnit worker 的 Logger | record 与 replay 都在独立子 JVM 运行（同一 `GamePieceVisualizerFixture` main 入口，mode 参数区分），子进程继承 `java.class.path` 与 `java.library.path`，不新增 Gradle 依赖/任务 |

## 改动对应

| 需求 | 涉及文件或行为 | 实施方式 | 验证 |
| --- | --- | --- | --- |
| FR-1~4 | `visualization/GamePieceVisualizer.java`（含 Source record） | 新建单文件，`computeFieldPieces` 包内可见 | 单元测试（8 项 + 1 fixture） |
| FR-5 | `GamePieceVisualizer` 不持有 IO/电机引用 | 代码审查 | 代码审查 |
| FR-6 | 电梯无 source | RobotContainer 空列表 | 代码审查 |
| FR-7 | REPLAY 一致性 | fixture SIM 记录 + 子进程 REPLAY 恢复，同组 Source/输入键 + 同一 production visualizer | `./gradlew test --tests 'frc.robot.visualization.GamePieceVisualizerTest'` + `./gradlew build` |
| FR-8 | AS 模型显示 | 直接打开 fixture `.wpilog` 选 field 看道具 | AS 截图（本机验证完成，保存到 `.trae/game-piece-visualizer/report-assets/`，本机截图，Git ignored） |
| 全部 | `RobotContainer.java` | afterScheduler 加 `gamePieceVisualizer.update()`；两个构造器加字段 | 集成测试 |
| 全部 | `GamePieceVisualizerTest.java`、`GamePieceVisualizerFixture.java` | 单元测试 + fixture（record/replay 共用 main 入口，子进程隔离） | `./gradlew build` |
| 全部 | `logging.md`、`coordinates-config.md`、`advantagescope/README.md`、`module-template.md`、`AGENTS.md`、`ARCHITECTURE.md` | 添加日志路径、坐标约定、AS 配置、开发导航、架构说明 | 文档审查 |