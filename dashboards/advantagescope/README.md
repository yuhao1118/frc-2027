# AdvantageScope 布局

`drive.json / vision.json / auto.json` 使用 AdvantageScope 4.x 保存布局结构。导入布局后打开 `validation/fullRobot/.../robot.wpilog`；场地页使用官方内置 `FRC:Axes` 通用坐标网格，无需私有机器人模型或 2027 场地资产。

四种颜色对应 GroundTruth、FusedPose、OdometryOnly、TargetPose，均为固定蓝方坐标。底盘图显示速度/供电，视觉图显示残差与决定，自动图显示阶段和灯效来源。批量 harness 日志没有完整灯效/调度数据，这些曲线只在完整 Robot 日志中出现。

布局按 Team254 实际 4.1 保存文件与当前官方 Field3dController/SourceList 配置生成，JSON 结构及关键日志键已检查。本机未通过 AdvantageScope GUI 做人工导入验收；安装新版后可将 cone 标记改成机器人模型。

复生成运行 `.tools/report-env/bin/python tools/build_review_assets.py`；绘图环境需要 matplotlib。统计图与 CSV 哈希在 `validation/figures/`，不使用虚构数据。
