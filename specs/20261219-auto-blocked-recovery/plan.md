# 实施计划

## 从入口到控制

- FR-1 由 `opmode/auto/RecoveryOpMode` 选择原 straight 的第一段，显式声明允许重试。其他入口不改变。每次调度重新构造跟随器及其局部状态。纯算法位于 `pathplanning`，仅读本周期时间、位姿与速度、上一周期命令及当前轨迹点。无传感器直读、全局可变状态或新线程。
- FR-2 仅在离下一道门足够远的正常移动段观察。参考和请求平移 ≥ 0.6 m/s，请求须指向参考切向前方。实测 ≤ 0.18 m/s 且 ≤ 参考的 25%，沿切向落后 ≥ 0.12 m，连续 0.18 s 的位移 ≤ 0.04 m 才确认。连续性断开重新计时。确认前不改变原轨迹。确认后停止推进 phase、门和回调，使用 Drive.stop 让下次发请求从实际状态起步。
- 先暂停 0.15 s，再朝冻结点平移，速度最多 0.45 m/s，保留原加速度限制。参考点必须在前方且距离 ≤ 0.60 m，侧偏 ≤ 0.12 m、朝向误差 ≤ 15°。实际前进、误差缩短并进入 0.08 m 才恢复。恢复时不追赶暂停消耗的时间，不直奔终点。仅用于事先确认净空的低风险段。
- FR-3 恢复总时限 1.50 s。短时试探无进展、预算耗尽、超出走廊或第二次受阻直接 BLOCKED。既有 `POSE_UNHEALTHY` 和 `REQUEST_FAILED` 在跟随计算之前退出，取消仍按调度器回调。门口纠偏的原有 GATE_TIMEOUT 独立有效。
- FR-4 `Auto/Recovery` 与 `Auto/Phase`、`GateIndex`、`Status`、`Drive/Request` 一起判读。控制层不读取模拟开关，重放依赖记录输入。终态的 Recovery 区分 NO_PROGRESS、DEADLINE、OUTSIDE_CORRIDOR、SECOND_STALL，均以 FAULT / BLOCKED 停车。普通算法和调度测试放 src/test。整车用 src/simtest 的 auto 场景，复用 #14 的 InhibitModules 与原终点判据。

## 取舍

门槛集中在 TrajectoryConstants，数值均为赛前实验值。未校准电流、外部障碍物感知及场地几何时，无从证实有人挡路或前方安全。电源受限、地毯摩擦、传感器漂移也可能引起误判。默认关闭。下一条路线由 OpMode 作者逐段评估，只对有缓冲空间且允许原向再尝试的段开启。
