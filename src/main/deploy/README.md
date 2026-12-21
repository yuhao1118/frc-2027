# 部署资源

主机器人队号为 6766。`choreo/` 保存官方 Choreo 项目和 `straight`、`arc`、`back` 三条练习轨迹。驾驶站的 `example` 先走 `straight`，等电梯就绪后用 `back` 返回。`back` 不单独登记为驾驶站选项。开发者在官方应用中制作、求解并导出，不手改轨迹样本。完整赛季路线留到 2027 开题后设计。

模型变化后在 Choreo 更新质量、惯量、几何、传动和电机参数并重新求解。PathPlanner 与独立物理仿真直接读 Java 模型，没有 deploy 模型 JSON。

视觉与定位共用 FieldAssembly 创建的 WPILib 内置 `FRC_2026_REBUILT_WELDED` 布局，2027 官方场地发布后替换 `field/` 的选择。
SystemCore 资源目录为 `/home/systemcore/deploy`，日志为 `/home/systemcore/logs`。

## 三桩练习

`practice-v2-6766-a-*.traj` 是独立工程 `practice-v2-6766-a.chor` 的本车导出，使用 Choreo 2027.0.0-alpha-3。参照[摆场和移植](../../../simulation/courses/practice-v2/README.md)按车型重新求解。正式构建的部署清单、源码备份和自动表均排除课程。桌面选 `-PsimInput=gui -Pcourse=sprint`。专用 `./gradlew build -PpracticeBuild=practice-v2` 以 PracticeMain 启动，静态部署表只有三条绕桩和一条绕柱标准轨迹，视觉使用内置的14 张标签的练习坐标。此命令不会发送任何资源。切回比赛时重建正式包，核对所有相机均已恢复当季布局。旧静态文件可能留在目标机上，正式代码不会登记它们。
