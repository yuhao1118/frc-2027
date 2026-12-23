# 部署资源

主机器人队号为 6766。`choreo/` 保存官方 Choreo 项目和 `straight`、`arc`、`back` 三条练习轨迹。驾驶站的 `example` 先走 `straight`，等电梯就绪后用 `back` 返回。`back` 不单独登记为驾驶站选项。开发者在官方应用中制作、求解并导出，不手改轨迹样本。完整赛季路线留到 2027 开题后设计。

模型变化后在 Choreo 更新质量、惯量、几何、传动和电机参数并重新求解。PathPlanner 与独立物理仿真直接读 Java 模型，没有 deploy 模型 JSON。

正式构建的视觉与定位共用 FieldAssembly 创建的 WPILib 内置 `FRC_2026_REBUILT_WELDED` 布局，2027 官方场地发布后替换 `field/` 的选择。
SystemCore 资源目录为 `/home/systemcore/deploy`，日志为 `/home/systemcore/logs`。

## 通用练习路线

[练习场](../../../simulation/fields/practice/README.md)提供桩、柱、坡、标线和标签。桌面训练有七个项目，专用实车练习包只提供四个标准项目；正式包不包含该练习场的项目与布局。手动可以按自己的路线开。运行前先摆正车身，选择项目只切换预览。自动开始会重设定位，车身还在原处。

| 动作 | 标准自动 | 开放自动，仅桌面 | 起点与观察重点 |
| --- | --- | --- | --- |
| 连环双 8 | `course-double-eight` | `open-double-eight` | S (4,4)，第一次经过 S 不停车 |
| 长边折返 | `course-sprint` | `open-sprint` | P (2,1)，到 Q (14.5,1) 后反向回 P |
| 穿桩 | `course-slalom` | `open-slalom` | L (1,5)，确认末弯转向与回家停车 |
| 穿门绕柱 | `practice-obstacle` | 无 | (5,4)，绕桁架南面、穿门、绕末柱南面、停入绿框 |

![本车轨迹和三桩放线](routes.svg)

| 项目与起点，单位 m | 车心路线 | 要看的动作 |
| --- | --- | --- |
| double-eight · S (4,4) | S → H↑ → A北← → L↓ → A南→ → H↑ → B北→ → J↓ → S←，再过 H↑ → B北→ → J↓ → C南→ → R↑ → C北← → J↓ → S | 第一次经过 S 不停。A 逆时针 1 圈，B 顺时针 2 圈，C 逆时针 1 圈 |
| sprint · P (2,1) | P → 4 → 8.25 → 12.5 → Q (14.5,1)，立刻倒车沿原路回 P | 不掉头。到 Q 时前后速度换号，记录最高速度、开始制动位置、冲过 Q 的距离 |
| slalom · L (1,5) | L → A北 → S → C北 → R (7,5)，反向经 C南 → B北 → A南 回 L | 六次过桩时车头依次为 +45°、−45°、+45°、−45°、+45°、−45°。R 处速度归零、朝向 0° |

### 选择和运行

蓝方，车头朝 +X。用 GUI 或 DS 选择[普通自动](../java/frc/robot/opmode/auto/PracticeRoutes.java)，预览应与实际摆位重合。红方、联盟未知、当前地图不符或文件缺失时不要启动。练习自动会拒绝这些条件。实车练习前由负责人确认场地、车辆净空和相机标签布局。

```sh
./gradlew run -PsimInput=gui -Pcourse=double-eight
./gradlew run -PsimInput=gui -Dfrc.sim.pose=5,4,0
./gradlew simAcceptance -Pscenario=course-auto -Pcourse=sprint -Ppace=standard
./gradlew simAcceptance -Pscenario=course-auto -Pcourse=slalom -Ppace=open
./gradlew simAcceptance -Pscenario=arena-obstacle
```

前两条只摆车。后面三条由模拟驾驶站选项目并启动。标准档的跟随上限为 3 m/s 和 3 m/s²。开放档用本车标称极速 5.21 m/s 和 5 m/s²。Choreo 中两档的规划加速度分别为 2.25 和 3.75 m/s²，给纠偏留出余量。

### 换车和打包

- 在官方 Choreo 打开[本车项目](choreo/practice-v3-6766-a.chor)，核对几何和动力输入后重求解，保留每段的停车、通过事件和裸名。路线由 `PracticeRoutes` 声明，`AutoFactory` 预热，普通 OpMode 在 DS 登记。换增益只改机器人控制和对照试验。
- 本车求解用 Choreo 2027.0.0-alpha-3。输入 46.2 kg、10.111 kg·m²、轮心 (±0.301361, ±0.301361) m、轮半径 50.8 mm、减速比 6.12245、摩擦系数 1.2。保险杠 0.90 × 0.90 m，Kraken X60 FOC 按 5785 rpm、60 A 估算轴端 1.180 N·m。外廓与电流是练习假设。核对本车实测后再用。
- 运行 `./gradlew build` 生成正式包，排除练习项目、练习 OpMode 和训练标签资源。`./gradlew build -PpracticeBuild=practice-v3` 仅构建练习包，带标签布局、四个标准项目和四份标准轨迹。两者都走 `Main`，均不携带物理库。两条命令都不会下载到实车。部署专用练习包需在现场授权后使用同一个 `-PpracticeBuild=practice-v3` 选项；恢复正式包时不得带这个选项，同时按[场地交接步骤](../../../simulation/fields/practice/README.md#现场怎样摆)恢复相机布局。部署任务不会删除设备上残留的静态文件（`deleteOldFiles=false`），但正式包不含练习 OpMode 或练习场资源，残留轨迹不会自行成为练习入口。
- 每次从 `Auto/TrajectoryName` 核对实际文件，按 `Auto/Phase` 对照目标、融合位置和仿真车身。跟随器的到位、超时和停车保护始终生效。换车后先查[净空和自动验收](../../../docs/reference/verification-scenarios.md#物理训练场)。
