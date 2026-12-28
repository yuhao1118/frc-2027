# 哪些功能可以在实车开启

[方法索引](../plan.md#方法索引) · [验证](../test-plan.md) · [本轮前的设计对照](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/DriveResponse.md)

原先的实车排除项、生成文件和独立仿真入口见[逐项清单](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/examples/DriveResponse.md#这次发现什么)。本次通过代码、编译与 SIM 核对，未部署或启动真实车辆。

| 入口 | 现在的边界 |
| --- | --- |
| 两个 Practice Auto、Back | 真实车型与 SIM 使用同一套目标、几何约束、定位检查、跟随、急停和取消处理。练习入口保留练习站约束 |
| 三桩调试 | 选择 `practice-three-post` 后，使用 [TunableDouble](TunableDouble.md)。没有专门的电流输出模式或试调菜单 |
| Utility | 实车和 SIM 都是 12 项，轮径 1 项、SysId 8 项、响应 3 项。场地不满足某项试验要求时不得启动该动作 |
| SIM 环境 | 物理世界、真值、脚本化驾驶输入和模拟设备仅在桌面。控制决策不读真值 |
| REPLAY | 仅读日志中的原始输入，恢复本次菜单、目标与参数。没有实体硬件写入或在线搜索 |

## 三项响应怎样进入实车

[DriveResponse](../../../src/main/java/frc/robot/commands/drive/DriveResponse.java) 负责一次调车。选择对应 Utility，先查完整练习图、定位、静止和走廊，运行期间使用八台电机的实测状态，退出一律停车。

| 看哪一个动作 | 继续保留的原始条件 |
| --- | --- |
| 定角 | 依次 0、15、−15、0、60、0、−60、0°，位移不超过 0.10 m，各步到位且停稳 0.15 s，12 s 超时 |
| 前进或后退 | 起步坐标系检查中线与两侧 0.15 m，行程 2 m，向前预留 0.35 m，反向预留 0.15 m。请求至多 1 m/s，横偏、倒滑、越程、实测速度与角速率继续拦截，8 s 超时 |
| 都要查 | 车头偏离起始角超过 8°、当前栅格不可行、丢定位、控制模式不符或反馈陈旧时不发下一拍目标 |

`Response/Result=FEEDBACK_FAULT` 时按顺序看 `RobotState/Pose/Precise`、`Healthy` 和 [32 路反馈](../../../docs/reference/logging.md#分轴反馈)。这次反向试验里，电机信号仍在更新，定位已经失效。`TorqueCurrentAmps` 是测量值，当前控制输出为双电压。

## 短程怎样选择

[选图文件](../../../src/main/navigation/field.properties) 决定打包地图。练习场的 `robotCourse=pathfind-short` 只打包短程所需资源。桌面临时选择用 `-Pcourse=pathfind-short`。短程与年度地图只提供单点 Auto。详见[部署资源](../../../src/main/deploy/README.md)和[调车步骤](../../../docs/guidance/drive-validation.md)。
