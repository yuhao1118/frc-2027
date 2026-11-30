# 过点跟随规则

`GatedTrajectoryFollower` 是纯算法：每周期接收时间、估计位姿与 robot-relative 速度，输出场地相对速度与状态。禁止访问 Drive、CAN、NT 或系统时钟；时间由调用方传入，可记录回放。

一条轨迹一次跟随，不做分段拼接。分段由调用方拆成多个命令。门序列由 `GateConfig.buildGates` 从轨迹的 `pass`/`settle` 事件构建，按时间排序；末端无 `settle` 自动补一个。镜像在调用方完成（`mirrorY` 保留事件时间戳，`sampleAt` 返回镜像位姿），再构造跟随器。

参考进度 `phase` 卡在未通过门的轨迹时间；命令速度始终是「轨迹速度前馈 + 位置 PID」同一公式，不按阶段切换或清零前馈。`phase` 卡住时参考位姿固定、前馈取该时刻的轨迹速度（settle 停车点为 0，pass 过点为过点速度），参考 pose 与速度都随 `phase` 连续，命令不出现两阶段跳变。仅向 settle 停车点收敛时按剩余距离进一步降速，pass 过点则让前馈带车流过。`pass` 进位置容差即放行（含窄容差扫掠，大幅跳变不扫掠）；`settle` 要求位置、朝向、速度、角速度同时达标并持续。仅在提前窗口内放行，防回环误判。纠偏超时返回失败，末端 settle 通过返回成功。

容差与调参来自 `AutoConstants`；增益沿用 `Drive` 示例值。输出场地相对速度，调用方按实际朝向转 robot-relative 交给 `Drive.runVelocity`，最终轮力由 PathPlanner generator 统一计算。
