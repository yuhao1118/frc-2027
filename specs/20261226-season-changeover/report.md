# 把 2025 场地重新接进来

[换季清单](spec.md) · [接入步骤](test-plan.md#r2-接入演练) · [本次导出的 arc.traj](assets/reefscape/arc.traj) · [复现](#如何复现)

**蓝方成功绕过 Reef，离车身最近的是终点旁的 Barge。** 车身真值最小净距 37.07 cm，停车后最大位置误差 1.52 cm。红方逐点检查了禁用预览，没有启动。错误地图让寻路在提交搜索前停车，错误标签让仿真在建车前停止装配。两种保护的适用范围不同。

2026-12-26，macOS arm64，JDK 25，[#28 的 r2 基线](https://github.com/yuhao1118/frc-2027/tree/81d9c8e26aebb49053fc9e26a4c74e8b38fc8565) 的临时副本。复用已有 2025 年份入口、Welded 标签和物理几何，实际重建导航目录、改目标和路线。没有新增年份、重画墙体、改默认场地或修改 #27。

## 哪些错误被拦住了

| 操作 | 实际结果 | 开题时怎么用 |
| --- | --- | --- |
| 移出 2025 导航目录，单独暂存 2025 | `stageSimDeploy` 因缺少 `2025/navgrid.json` 失败。补入 [PathPlanner v2025.2.7 原图](https://github.com/mjansen4857/pathplanner/blob/8157052a9e825044dd810c03a76d5d4e8912c972/resources/default_navgrid.json) 后通过 | 对照类路径、桌面暂存和日志原文。新导航点 (7.00,4.05,0°) 比原点位向西 25 cm，能识别旧参数 |
| G1 只把测试部署图换成 2026 | `navgrid identity` | 运行时原文与所选资源不一致，先查部署目录 |
| G2 把 2025 源图和部署图都换成 2026，保留 2025 布局和参数 | `field_size` | 两份原文可以同时放错。另查尺寸和已知通行点 |
| T1 保留场名、长宽和全部 22 个 ID，只换名义布局的 18 号姿态 | `名义布局与实体场地不符 2025 FRC Reefscape Welded` | 同号标签也会移动。18 号由 (3.6576,4.0259,0.308102) m 换成 (4.6256194,3.4312352,1.12395) m，实体保持 2025 |

普通测试先跑 G0 → G1 → G0、T0 → T1 → T0（0 表示正确配置），单测 G2，换回正确图后再跑前两组。三项不同用例，首轮共五次执行全部通过。两种错图都实际调度了 `PathfindToPose`，结果为 `FAULT / MAP_UNAVAILABLE`，搜索提交 0 次，未重置位姿，线速度和角速度请求为零。这里用测试 IO 与可计数的搜索替身。固定轨迹没有同样的地图检查。

恢复后，整车源日志的地图及参数原文与候选文件一致。按 ID 对照 WPILib alpha-8 的 2025 Welded，22 张实体标签的平移和四元数最大差均小于 10⁻¹²（四元数取同号或反号的较小差）。若名义与实体同时用了同一份错误布局，装配比较仍可能通过。现场仍需独立测量。

## 一条路线，两侧预览

原 `arc` 三点为 (2,2,0)、(3,2.25,0.5)、(4,3,1)，单位 m、rad。改用[当前车型输入](https://github.com/yuhao1118/frc-2027/blob/81d9c8e26aebb49053fc9e26a4c74e8b38fc8565/src/main/deploy/choreo/practice-v3-6766-a.chor)和下列四个固定编辑点。官方 CLI 报 `Exit: success`，生成 192 个时间递增样本，车型数值与项目一致，导出和桌面加载文件逐字节一致。速度、加速度与角速度峰值分别为 1.49961 m/s、1.49959 m/s²、0.37674 rad/s。

| 时刻 s | 蓝方车心 (x, y) m | 编辑朝向 | 线速度 m/s |
| ---: | --- | ---: | ---: |
| 0 | (2.25, 4.05) | 0° | 0 |
| 2.14126 | (3.10, 1.80) | −20° | 1.499 |
| 4.13210 | (5.95, 1.80) | 20° | 1.499 |
| 6.31540 | (7.00, 4.05) | 30° | 0 |

运行号 `06ef939e-b926-4b1d-9c77-785dae4d55f7`，以下时间均为源日志秒。两侧分别读取禁用段站位 1 和 4，取最后的稳定预览。逐点使用导出样本和 (17.548−x, 8.052−y, θ+π) 独立核对，192 点全部满足 10⁻⁶ m 和 10⁻⁶ rad 的数值比较。Choreo 把末样本写成 0.52360 rad，精确目标比较用该输出精度，另按原定 30° 重算停车峰值。

![红方预览绕过右侧 Reef，蓝车仍停在左侧原位](assets/reef-red.png)

红方禁用预览，选时 902555.320 s。橙线从 (15.298,4.002) 到 (10.548,4.002) m，终向约 −150°。切站只换了预览，模型没有移动。

![蓝方禁用预览从本车绕过左侧 Reef](assets/reef-blue.png)

蓝方禁用预览，选时 902555.570 s。蓝车位于 (2.25,4.05) m，车头朝 +X。蓝方启动帧与最后预览的整条轨迹相同，定位重置与真实摆位相符。车旁细线为界面绘制的尾迹，量距用源日志中的活动区间。

## 净距和停车

两条起终点直线距各自 Reef 中心仅 24 mm，都会穿入实体。求解后离线检查蓝方样本到 Reef 中心的最小距离，扣除 Reef 外接半径和车身半径仍余 0.58 m 以上。相邻样本最长约 5.65 cm。整车判据再用 [PathClearance](../../src/simtest/java/frc/robot/course/PathClearance.java) 对边界和七个实体逐段测量，扣除 0.90 m 方形保险杠的外接半径 0.6364 m。该方法独立于导航栅格，使用日志采样点间的线段近似，不是连续物理轨迹的精确重建。

| 对象 | 最小净距 | 最近实体 | 出现位置 |
| --- | ---: | --- | --- |
| 红方预览 | 37.56 cm | Barge | 第 191 → 192 点 |
| 蓝方预览 | 37.56 cm | Barge | 第 191 → 192 点 |
| 蓝方跟随参考 | 37.56 cm | Barge | 902561.939923 s 所在段 |
| 蓝方车身真值 | 37.07 cm | Barge | 902561.939923 s 所在段 |

四项均超过 5 cm。活动期接触计数为零，运行期间同拍参考与车心真值的平移差峰值 2.93 cm。停车判据从独立目标 (7,4.05,30°) 计算，动态导航参数中的 0° 不参与固定路线验收。

![蓝车在橙线终点停止，真值坐标 7.005、4.064 米，约 29.98 度](assets/reef-stop.png)

902562.380 s 的 AdvantageScope 画面。实际停车判定覆盖整个观测窗。

- 902555.620438 s 蓝方启动。902561.940–902562.043 s 末端连续停车约 0.103 s，成功前保持零请求。902562.043112 s 记录 `SUCCESS` 和 `FollowTrajectory FINISH`。
- 成功至 902562.410 s 约 0.367 s 内底盘请求为 `Idle`。真值误差峰值 1.52 cm、0.0212°，融合峰值 1.49 cm、0.0452°，均小于 3 cm、1.5°。末段 0.11 s 的真值线速度、角速度峰值按四位小数为 0.0000 m/s、0.0001 rad/s，限值为 0.10 m/s、0.12 rad/s。902562.419860 s 禁用，退出检查通过。
- **启动前有异常。** 终端出现看门狗与周期超时警告。首个有效物理帧在 902554.891444 s，已累计溢出 495 个缓存样本。其前一条记录在 902533.577984 s，不能据此确认启动阶段一直正常。蓝方启动的 679 个记录周期内计数始终为 495，丢时为 0，物理和电池均有效。按 [ArenaChecks.valid](../../src/simtest/java/frc/robot/drive/ArenaChecks.java) 的活动期判据通过，未确定启动前溢出的根因。

一次整车运行，PID 51552，08:41:13–08:41:44（UTC+8，含 Gradle）。启动前多次检查 Tunable 进程和 5810，未见占用，退出后复查端口已释放。场景完成、JUnit 1 项通过、Gradle 成功。恢复原资源和测试后按 [A](test-plan.md#离线检查) 回归，24 类 217 项普通测试通过，无跳过。源日志、CSV、终端记录与 JUnit XML 仅留本机。

**未覆盖** 红方执行、新的动态整车或手动驾驶、REPLAY、实体标签与相机、实车停车、其他平台的年度场景及正式赛季任务。没有开放红方动态寻路。r1 的 Auto 和 Back 历史记录与本次固定路线分开计。

## 复现检查与交付边界

从下文提取临时改动并应用到已恢复的副本，重跑三项错配用例及恢复步骤，重新生成轨迹、编译整车场景并暂存。五次测试执行通过，第二次求解输出与本次实际使用的文件逐字节一致。没有再次占用 5810。撤销临时测试和资产后 Git 工作区干净，已移除副本。

日常回归沿用 [FieldGridTest](../../src/test/java/frc/robot/field/FieldGridTest.java) 的地图校验、[SeasonGeometryTest](../../src/test/java/combata/world/SeasonGeometryTest.java) 的实体与通道检查，以及现有命令和整车场景。附录中的五份改动只服务这次演练。PR 的文件都在本任务目录，实际部署目录、菜单和 CI 没有变动。

- `reefDeploy` 和 `reefWrongSource` 实际换图，检查寻路命令拒绝、零提交和停车。`reefTags` 只换一个同号标签的姿态，检查整车装配能否发现错配。三项普通测试都在隔离副本运行。
- `reef-arc` 临时借用 `arc` 入口。场景发送驾驶站输入，`SeasonRouteChecks` 分别核对预览、参考和车身真值，`AutoChecks.finish` 使用演练终点检查停车。正式路线仍须独立登记、打包和验收。

**2026-12-26 复核主线复现入口。** 在 `7f3ada4` 的独立副本执行下文第 1、2 步。缺图时 `stageSimDeploy` 按预期失败。恢复后，附录补丁可直接应用。三轮 Gradle 分别用时 7、1、1 秒，JUnit 分别通过 2、1、2 项，无跳过。两种错图和单张标签错位均得到上表中的拒绝原因。恢复后再次读到 22 张标签和目标 (7,4.05,0°)，类路径图、桌面部署图与原图逐字节相同。撤销补丁和临时输入后副本干净，已移除。本轮未重新求解或启动整车。

**本次复核计时。** 在 macOS arm64、JDK 25 上，对 `88dbe62` 和整理后的分支各跑一次 `./gradlew --offline --max-workers=2 --console=plain :test --rerun`。两次 JUnit XML 都是 51 类、357 项通过，零跳过。按 `/usr/bin/time -p` 的 real 计时，分别为 97.49 s 和 87.61 s。两份测试代码完全相同，时差不能归因于文档整理。此前的 217 项为定向回归，临时副本的 2 + 1 + 2 次执行单列，不计入日常测试。

## 如何复现

从含本报告的仓库根目录操作。复现副本取主线 [7f3ada4](https://github.com/yuhao1118/frc-2027/tree/7f3ada4ed53e1f36606a481071414cb325c3132d)，它与当时演练用的 `81d9c8e` 在 `specs/` 以外完全一致。报告和输入从当前目录读取。准备 JDK 25 和[桌面依赖](../../docs/guidance/environment.md)，下例使用离线缓存。只有重新求解才需要官方 Choreo CLI。不能在日常工作区替换标定路线。

### 1. 建副本，接入资产

```sh
D="$PWD/specs/20261226-season-changeover"
R=$(mktemp -d)
git worktree add --detach "$R/robot" 7f3ada4ed53e1f36606a481071414cb325c3132d
cd "$R/robot"
unset HALSIM_EXTENSIONS AKIT_LOG_PATH
mv src/main/navigation/2025 "$R/original"
./gradlew --offline --max-workers=2 :stageSimDeploy -PsimWorld=2025
```

上一步应明确报告缺图。本次取回上游原图并以 `cmp` 确认与移出文件相同，均为 9149 字节。重跑可直接从这份一致的原图恢复。参数从[接入演练](test-plan.md#r2-接入演练)的 properties 块提取。

```sh
mkdir src/main/navigation/2025
cp "$R/original/navgrid.json" src/main/navigation/2025/
sed -n '/^```properties$/,/^```$/p' "$D/test-plan.md" | sed '1d;$d' >src/main/navigation/2025/practice.properties
./gradlew --offline --max-workers=2 :processResources :stageSimDeploy -PsimWorld=2025 :simtestClasses
cmp src/main/navigation/2025/navgrid.json build/resources/main/navigation/2025/navgrid.json
cmp src/main/navigation/2025/navgrid.json build/sim/2025/src/main/deploy/pathplanner/navgrid.json
sed -n '/^```diff$/,/^```$/p' "$D/report.md" | sed '1d;$d' >"$R/tests.diff"
git apply --check "$R/tests.diff" && git apply "$R/tests.diff"
```

### 2. 配错、恢复、再检查

`reefDeploy` 在测试进程的部署目录临时放入真实文件，经版本 1 的 `loadGrid` 和调度器验证。G2 须另起测试进程才能同时换掉类路径原图。`reefTags` 逐次建独立物理世界，经 `WorldAssembly.build` 校验。测试代码在下面折叠区，含所有 import 和接线。

每条 Gradle 命令结束后，先保存 `build/test-results/test/` 下的 XML，再运行下一条。只复核错配时，三轮结束后按第 4 步末尾的撤销命令恢复副本，跳过求解和整车运行。

```sh
./gradlew --offline --max-workers=2 :test --no-build-cache \
  --tests 'frc.robot.commands.drive.PathfindToPoseTest.reefDeploy' \
  --tests 'combata.world.SeasonGeometryTest.reefTags'
cp src/main/navigation/2026/navgrid.json src/main/navigation/2025/navgrid.json
./gradlew --offline --max-workers=2 :stageSimDeploy -PsimWorld=2025 :test --no-build-cache \
  --tests 'frc.robot.commands.drive.PathfindToPoseTest.reefWrongSource'
cp "$R/original/navgrid.json" src/main/navigation/2025/
./gradlew --offline --max-workers=2 :test --no-build-cache \
  --tests 'frc.robot.commands.drive.PathfindToPoseTest.reefDeploy' \
  --tests 'combata.world.SeasonGeometryTest.reefTags' :stageSimDeploy -PsimWorld=2025
```

### 3. 编辑与求解

在副本 Choreo 目录，仅重写 `params.waypoints`，约束保持不变。下列输入编辑用 Python 3，求解由官方 CLI 完成。把官方可执行文件放在 `PATH`。本机版本输出 `2027.0.0-alpha.3`。

```sh
cd src/main/deploy/choreo
python3 - <<'PY'
import json, math, copy
from pathlib import Path
p=Path("arc.traj")
doc=json.loads(p.read_text())
template=doc["params"]["waypoints"][0]
points=[]
for x,y,degrees in [(2.25,4.05,0),(3.10,1.80,-20),(5.95,1.80,20),(7.00,4.05,30)]:
    point=copy.deepcopy(template)
    for key,v,unit in [("x",x,"m"),("y",y,"m"),("heading",math.radians(degrees),"rad")]:
        point[key]={"exp":f"{v} {unit}","val":v}
    points.append(point)
doc["params"]["waypoints"]=points
p.write_text(json.dumps(doc,indent=1))
PY
choreo-cli --version
choreo-cli --chor "$PWD/practice-v3-6766-a.chor" --generate --trajectory arc
cd "$R/robot"
```

确认成功日志、车型、路点、时序、首末停车和全程余量。只复查已求解路线可跳过本节的编辑与求解，在副本根目录执行 `cp "$D/assets/reefscape/arc.traj" src/main/deploy/choreo/`。不要将重新求解的输出当作本次原始样本。

### 4. 串行跑一次

```sh
./gradlew --offline --max-workers=2 :simtestClasses :stageSimDeploy -PsimWorld=2025
cmp src/main/deploy/choreo/arc.traj build/sim/2025/src/main/deploy/choreo/arc.traj
lsof -nP -iTCP:5810 -sTCP:LISTEN
```

仅在 Tunable 等任务结束本轮、5810 无监听者时运行。场景用年度普通摆位 `MANUAL`，输入为 `scenario`。在禁用状态选红、切蓝，随后调用现有 `AutoScenarios.complete`。仍由原生 `arc` 入口预览与跟随。新增场景只存在于副本，#27 的日常年度菜单不会加载它。

```sh
./gradlew --offline --max-workers=2 simAcceptance -Pscenario=reef-arc -PsimWorld=2025 \
  "-Dfrc.sim.pose=2.25,4.05,0" -Dfrc.sim.vision.streams=false --no-build-cache
lsof -nP -iTCP:5810 -sTCP:LISTEN
```

用终端打印的本次 `source.wpilog` 绝对路径设置 `LOG`，用项目外 [RobotPy 环境](../../docs/guidance/workspace-setup.md)执行。运行号和时间随每次启动变化。

```sh
python -I scripts/wpilog_query.py events "$LOG"
python -I scripts/wpilog_query.py values "$LOG" --field /DriverStation/Enabled \
  --field /DriverStation/AllianceStation --field /RealOutputs/Simulation/Physics/Overflow \
  --field /RealOutputs/Simulation/Physics/RunValid --field /RealOutputs/Simulation/Physics/DroppedSeconds \
  --field /RealOutputs/Simulation/GroundTruth --field /RealOutputs/RobotState/Pose/FusedPose \
  --field /RealOutputs/Simulation/Battery/RunValid --field /RealOutputs/Simulation/Arena/ContactCount \
  --field /RealOutputs/Auto/Result --field /RealOutputs/Drive/Request \
  --field /RealOutputs/Auto/TargetPose --out "$R/run.csv"
```

本次 AdvantageScope 27.0.0-beta-2 拒绝直接载入旧 alpha-6 仪表盘。改用独立会话打开源日志，新建 2D Field，选 2025 Welded、方向 2。橙色轨迹绑定 `/RealOutputs/Auto/Trajectory`，蓝车绑定 `/RealOutputs/Simulation/GroundTruth`。相邻两次切站按日志站位定位，不能只看 `run.txt` 的默认蓝方。取证后已关闭该会话。

保留结果后仅在本次临时副本撤销测试改动，恢复输入并按 A 回归。本次排版用过 `spotlessApply`，附录已经是排版后的最终版本。

```sh
git apply -R --check "$R/tests.diff" && git apply -R "$R/tests.diff"
git restore -- src/main/navigation/2025/practice.properties src/main/deploy/choreo/arc.traj
git status -sb
```

<details>
<summary>五个临时测试文件的完整改动（仅用于上述基线）</summary>

```diff
diff --git a/src/simtest/java/frc/robot/SimScenario.java b/src/simtest/java/frc/robot/SimScenario.java
index 7ca07c3..46bc1e4 100644
--- a/src/simtest/java/frc/robot/SimScenario.java
+++ b/src/simtest/java/frc/robot/SimScenario.java
@@ -10,6 +10,7 @@ import frc.robot.course.CourseChecks;
 import frc.robot.course.CourseScenarios;
 import frc.robot.course.PathfindChecks;
 import frc.robot.course.PathfindScenarios;
+import frc.robot.course.SeasonRouteChecks;
 import frc.robot.drive.ArenaChecks;
 import frc.robot.drive.ArenaScenario;
 import frc.robot.drive.DriveChecks;
@@ -27,6 +28,8 @@ import frc.robot.vision.VisionChecks;
 import java.util.List;
 import java.util.function.BiConsumer;
 import java.util.function.Consumer;
+import sim.SimDriver.Mode;
+import sim.SimDriver.Station;

 record SimScenario(
     String name,
@@ -229,6 +232,18 @@ record SimScenario(
               (s, p) -> CourseScenarios.drive(s, p, Exercise.COURSE_BLOCKED),
               List.of(CourseChecks::blocked),
               Exercise.COURSE_BLOCKED),
+          new SimScenario(
+              "reef-arc",
+              "红蓝预览，蓝方绕 Reef 停车",
+              (s, pose) -> {
+                if (!WorldOptions.read(Exercise.MANUAL).world().equals("2025"))
+                  throw new IllegalArgumentException("仅供 2025 演练");
+                s.select(Station.RED, Mode.AUTO, "arc");
+                s.waitFor("红方固定预览", () -> "arc".equals(s.output("Auto/TrajectoryName")));
+                AutoScenarios.complete(s, pose, "arc");
+              },
+              List.of(SeasonRouteChecks::verify),
+              Exercise.MANUAL),
           fullRoute("arc", "弧线停车"),
           new SimScenario("disable", "行驶中禁用", AutoScenarios::disable, List.of(AutoChecks::disable)),
           new SimScenario(
diff --git a/src/simtest/java/frc/robot/auto/AutoChecks.java b/src/simtest/java/frc/robot/auto/AutoChecks.java
index 71d89b5..abe4abd 100644
--- a/src/simtest/java/frc/robot/auto/AutoChecks.java
+++ b/src/simtest/java/frc/robot/auto/AutoChecks.java
@@ -26,10 +26,14 @@ public final class AutoChecks {
   }

   public static void finish(SimLog run, String route) {
+    finish(run, route, expectedBlueEndpoint(route));
+  }
+
+  public static void finish(SimLog run, String route, Pose2d expected) {
     int moving = checkStart(run, route);
     var active = run.active();
     int end = find(active, moving, "路线终态", frame -> !"RUNNING".equals(frame.output("Auto/Result")));
-    checkFinish(active, end, route, expectedBlueEndpoint(route));
+    checkFinish(active, end, route, expected);
   }

   private static void checkFinish(List<Frame> active, int end, String route, Pose2d expected) {
diff --git a/src/test/java/combata/world/SeasonGeometryTest.java b/src/test/java/combata/world/SeasonGeometryTest.java
index 4457503..8c29a99 100644
--- a/src/test/java/combata/world/SeasonGeometryTest.java
+++ b/src/test/java/combata/world/SeasonGeometryTest.java
@@ -5,9 +5,14 @@ package combata.world;
 import static org.junit.jupiter.api.Assertions.*;

 import combata.world.WorldOptions.Exercise;
+import java.util.ArrayList;
 import java.util.List;
 import java.util.Properties;
+import org.frcsim.physics.MujocoWorld;
 import org.junit.jupiter.api.Test;
+import org.wpilib.fields.Field;
+import org.wpilib.fields.FieldTag;
+import org.wpilib.fields.Fields;

 class SeasonGeometryTest {
   @Test
@@ -71,4 +76,54 @@ class SeasonGeometryTest {
     p.setProperty("frc.sim.pose", pose);
     WorldOptionsTest.place(WorldOptions.parse(Exercise.MANUAL, p));
   }
+
+  @Test
+  void reefTags() {
+    var props = new Properties();
+    props.setProperty("frc.field", "2025");
+    var options = WorldOptions.parse(Exercise.MANUAL, props);
+    var original = Field.loadField(Fields.FRC_2025_REEFSCAPE_WELDED);
+    var other = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
+    var tags = new ArrayList<>(original.getTags());
+    assertEquals(22, tags.size());
+    tags.replaceAll(
+        t -> {
+          if (t.getID() == 18) return new FieldTag(18, other.getTagPose(18).orElseThrow());
+          return t;
+        });
+    var mixed =
+        new Field(
+            original.name,
+            original.season,
+            original.game,
+            original.fieldImage,
+            original.length,
+            original.width,
+            original.program,
+            tags);
+    assertEquals(original.getName(), mixed.getName());
+    assertEquals(original.getFieldLength(), mixed.getFieldLength());
+    assertEquals(original.getFieldWidth(), mixed.getFieldWidth());
+    for (int id = 1; id <= 22; id++) {
+      var a = original.getTagPose(id).orElseThrow();
+      var b = mixed.getTagPose(id).orElseThrow();
+      assertEquals(id != 18, a.equals(b));
+    }
+    for (var nominal : List.of(original, mixed, original)) {
+      try (var world = new MujocoWorld(PhysicsLoop.STEP)) {
+        if (nominal == mixed) {
+          var error =
+              assertThrows(
+                  IllegalArgumentException.class,
+                  () -> WorldAssembly.build(world, options, nominal));
+          assertTrue(error.getMessage().contains("名义布局与实体场地不符"));
+          System.out.println(error.getMessage());
+        } else {
+          var assembly = WorldAssembly.build(world, options, nominal);
+          assertEquals(original.getTags(), assembly.field().getTags());
+          System.out.println("Welded tags " + assembly.field().getTags().size());
+        }
+      }
+    }
+  }
 }
diff --git a/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java b/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java
index cecde33..108f415 100644
--- a/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java
+++ b/src/test/java/frc/robot/commands/drive/PathfindToPoseTest.java
@@ -4,6 +4,7 @@ package frc.robot.commands.drive;

 import static org.junit.jupiter.api.Assertions.*;

+import frc.robot.Constants.Mode;
 import frc.robot.commands.drive.DriveCommands.Result;
 import frc.robot.commands.drive.PathfindToPose.Reason;
 import frc.robot.field.FieldAssembly;
@@ -17,6 +18,8 @@ import frc.robot.subsystems.drive.DriveConfig;
 import frc.robot.subsystems.drive.DriveStateSnapshot;
 import frc.robot.subsystems.drive.DriveStateSnapshot.Quality;
 import frc.robot.support.FakeDriveIO;
+import java.nio.file.Files;
+import java.nio.file.Path;
 import java.util.List;
 import java.util.Optional;
 import java.util.concurrent.atomic.AtomicInteger;
@@ -37,6 +40,7 @@ import org.wpilib.math.geometry.Twist2d;
 import org.wpilib.math.kinematics.ChassisVelocities;
 import org.wpilib.simulation.DriverStationSim;
 import org.wpilib.simulation.SimHooks;
+import org.wpilib.system.Filesystem;
 import org.wpilib.system.Timer;

 class PathfindToPoseTest {
@@ -378,4 +382,45 @@ class PathfindToPoseTest {
     finished(Result.TIMEOUT, Reason.GATE_TIMEOUT);
     assertEquals(0, rig.submitted);
   }
+
+  @Test
+  void reefDeploy() throws Exception {
+    reefGrid("2025", "");
+    reefGrid("2026", "navgrid identity");
+    reefGrid("2025", "");
+  }
+
+  @Test
+  void reefWrongSource() throws Exception {
+    reefGrid("2025", "field_size");
+  }
+
+  private void reefGrid(String year, String problem) throws Exception {
+    var file = Filesystem.getDeployDirectory().toPath().resolve("pathplanner/navgrid.json");
+    assertTrue(file.toAbsolutePath().normalize().startsWith(Path.of("").toAbsolutePath()));
+    assertFalse(Files.exists(file));
+    Files.createDirectories(file.getParent());
+    var previous = System.setProperty("frc.field", "2025");
+    try (var field = FieldAssembly.start(Mode.SIM)) {
+      Files.copy(Path.of("src/main/navigation", year, "navgrid.json"), file);
+      var grid = FieldAssembly.loadGrid(Mode.SIM, field);
+      System.out.println("Grid " + year + " " + grid.goal() + " " + grid.error());
+      if (problem.isEmpty()) {
+        assertTrue(grid.ready(), grid.error());
+        assertEquals(new Pose2d(7, 4.05, Rotation2d.ZERO), grid.goal());
+        return;
+      }
+      assertFalse(grid.ready());
+      assertTrue(grid.error().contains(problem), grid.error());
+      var blocked = new PathfindingRig(grid);
+      command = command(blocked);
+      start(new Pose2d(2.25, 4.05, Rotation2d.ZERO));
+      finished(Result.FAULT, Reason.MAP_UNAVAILABLE);
+      assertEquals(0, blocked.submitted);
+    } finally {
+      Files.deleteIfExists(file);
+      if (previous == null) System.clearProperty("frc.field");
+      else System.setProperty("frc.field", previous);
+    }
+  }
 }
diff --git a/src/simtest/java/frc/robot/course/SeasonRouteChecks.java b/src/simtest/java/frc/robot/course/SeasonRouteChecks.java
new file mode 100644
index 0000000..e95e04b
--- /dev/null
+++ b/src/simtest/java/frc/robot/course/SeasonRouteChecks.java
@@ -0,0 +1,111 @@
+// 在同一次禁用段核对换边，只让蓝方出发。
+// 用实际场馆轮廓分别测预览、参考和车身净距，停车交给已有断言。
+package frc.robot.course;
+
+import static org.junit.jupiter.api.Assertions.*;
+
+import com.google.gson.JsonParser;
+import frc.robot.auto.AutoChecks;
+import frc.robot.support.SimLog;
+import frc.robot.support.SimLog.Frame;
+import java.io.IOException;
+import java.io.UncheckedIOException;
+import java.nio.file.Files;
+import java.nio.file.Path;
+import org.wpilib.math.geometry.Pose2d;
+import org.wpilib.math.geometry.Rotation2d;
+
+public final class SeasonRouteChecks {
+  private SeasonRouteChecks() {}
+
+  private static Pose2d[] points(Frame f) {
+    assertEquals("arc", f.output("Auto/TrajectoryName"));
+    return f.data().get("RealOutputs/Auto/Trajectory", Pose2d.struct, new Pose2d[0]);
+  }
+
+  private static Frame preview(SimLog run, long station) {
+    return run.before().reversed().stream()
+        .filter(
+            f ->
+                f.data().get("DriverStation/AllianceStation", 0L) == station
+                    && f.data().get("DriverStation/OpMode", "").equals("arc")
+                    && f.output("Auto/Name").equals("arc"))
+        .findFirst()
+        .orElseThrow();
+  }
+
+  private static void same(Pose2d expected, Pose2d actual) {
+    assertEquals(0, expected.getTranslation().getDistance(actual.getTranslation()), 1e-6);
+    assertEquals(0, expected.getRotation().minus(actual.getRotation()).getRadians(), 1e-6);
+  }
+
+  public static void verify(SimLog run) {
+    try {
+      check(run);
+    } catch (IOException e) {
+      throw new UncheckedIOException(e);
+    }
+  }
+
+  private static void check(SimLog run) throws IOException {
+    var red = preview(run, 1);
+    var blue = preview(run, 4);
+    assertTrue(red.time() < blue.time());
+    var active = run.active();
+    var first = active.getFirst();
+    assertEquals("2025", first.output("Simulation/Run/World"));
+    assertTrue(first.flag("RealOutputs/Pathfinding/MapReady"));
+    var samples =
+        JsonParser.parseString(Files.readString(Path.of("src/main/deploy/choreo/arc.traj")))
+            .getAsJsonObject()
+            .getAsJsonObject("trajectory")
+            .getAsJsonArray("samples");
+    var r = points(red);
+    var b = points(blue);
+    assertEquals(samples.size(), r.length);
+    assertEquals(samples.size(), b.length);
+    assertTrue(b.length > 2);
+    assertArrayEquals(b, points(first));
+    var north = new PathClearance(first);
+    var south = new PathClearance(first);
+    for (int i = 0; i < b.length; i++) {
+      var sample = samples.get(i).getAsJsonObject();
+      double x = sample.get("x").getAsDouble();
+      double y = sample.get("y").getAsDouble();
+      double yaw = sample.get("heading").getAsDouble();
+      same(new Pose2d(x, y, new Rotation2d(yaw)), b[i]);
+      same(new Pose2d(17.548 - x, 8.052 - y, new Rotation2d(yaw + Math.PI)), r[i]);
+      if (i == 0) continue;
+      north.measure(r[i - 1], r[i], i);
+      south.measure(b[i - 1], b[i], i);
+    }
+    System.out.printf("预览 %.6f / %.6f 共 %d 点%n", red.time(), blue.time(), b.length);
+    var start = new Pose2d(2.25, 4.05, Rotation2d.ZERO);
+    // Choreo 在时间样本中将 30° 写到小数点后五位。
+    var goal = new Pose2d(7, 4.05, new Rotation2d(.52360));
+    same(start, b[0]);
+    same(goal, b[b.length - 1]);
+    same(start, first.pose("Drive/PoseReset"));
+    same(start, first.pose("Simulation/GroundTruth"));
+    south.checkDetour(start, goal);
+    // 两侧直线均越过 Reef 中心，偏离中心线 24 mm，小于内切半径。
+    assertTrue(r[0].getX() > 13.058677 && r[r.length - 1].getX() < 13.058677);
+    assertEquals(4.002, r[0].getY(), 1e-6);
+    assertEquals(4.002, r[r.length - 1].getY(), 1e-6);
+    north.verify("红方预览");
+    south.verify("蓝方预览");
+    var truth = new PathClearance(first);
+    var reference = new PathClearance(first);
+    var prev = first;
+    for (var f : active) {
+      assertEquals(0, f.integer("RealOutputs/Simulation/Arena/ContactCount"));
+      reference.measure(prev.pose("Auto/TargetPose"), f.pose("Auto/TargetPose"), f.time());
+      truth.measure(
+          prev.pose("Simulation/GroundTruth"), f.pose("Simulation/GroundTruth"), f.time());
+      prev = f;
+    }
+    reference.verify("参考");
+    truth.verify("真值");
+    AutoChecks.finish(run, "arc", goal);
+  }
+}
```

</details>
