# 测试计划

Revision r2 / approved（桌面验收完成；真车未验）/ 用户确认：r2 已批准，原话（2026-12-05）「可以执行」。桌面可跑项已验，真车 FR-010 未验。

范围：本次必需的模式、平台、场景。普通测试桌面可跑；SIM/REPLAY 在本机；真车与 AS GUI 跨平台另行授权验收。未跑不填通过，不预填 passes。

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 | 实际结果 |
| --- | --- | --- | --- | --- |
| FR-001 | 配置身份 | `./gradlew build`；比对生成 `TunerConstants6766` 含旧 ID/offset/ratio/track/wheel/`can_s1`/Pigeon30 | build 通过；字段吻合 | PASS：build 成功；生成文件含 `can_s1`/Pigeon30/FL7/8/12+.18677 等 |
| FR-002 | 增益换算 | 单元测试：旧 drive kP/kV/kA ÷ 6.026785714、kS 不变；steer 原值；断言数值 | 换算值精确匹配（kP=.15965973333333333 等） | PASS：`TalonConfigs6766Test`(3) 全 PASS |
| FR-002 | 增益生成 + apply | 代码审查 `TalonConfigs6766` factory 新对象；`DriveIOCombatA` 调 `configureSlot0`，只 apply Slot0；B 不调用；非 OK→`resetFault`→`stop()` | 仅 COMBAT_A 真实路径；SIM/REPLAY 不碰；无自制重试 | PASS(代码+单测)：代码审查符合；真实设备未验 |
| FR-004 | 模型统一 | 代码审查 PP config 与 PhysicsWorld 共用 CombatA DriveModel；Choreo straight/arc 重求解；CombatB 不回归 | 同一 mass46.2/inertia10.111/ratio/radius；B 仍 54/6.0/Falcon | PASS：Choreo exit success，tmax=1.1469551282051285=Kt×60A；B 不回归 |
| FR-005 | SIM 完整驾驶+电梯 | 生产 Robot SIM（`./gradlew run`）：底盘驾驶、D-pad 上/下、禁用 | wpilog：底盘速度响应；电梯 1.10/0.20（容差 .02、稳定 .05mps/.2s）；禁用 0V 下落 | PASS：2430 帧，低位稳定 4.069s@0.201m、高位 9.090s@1.101m、47 帧同时驾驶+电梯、禁用 0V 下落 0.204m |
| FR-006 | 可视化字段 | 读 SIM wpilog：`Robot/Components` 恰好 5 项纯 robot-relative；Z 随 h 函数；component4 固定 | 5 项；Z 随高度变化；component4 固定；base 不在数组 | PASS：最大逐项坐标误差 2.22e-16；height input/output 差 0；运动时 goal/height 差 0.901m |
| FR-006 | AdvantageScope 真实截图 | 本机 AS 26.0.0 选 assets 父文件夹，base 绑 FusedPose、`Robot/Components` 绑 component；低位与高位截图 | 真实 GUI 截图显示机身随机动、电梯伸缩 | PASS：三张真实截图 `robot-{low,high,high-yaw90}.jpg` |
| FR-008 | base yaw 校验 | base yaw 转 90deg 后组件仍 robot-relative | AS 不二次 field transform；组件相对机身不动 | PASS：yaw 89.79° 在 90±2 内；组件随机身 |
| FR-007 | REPLAY 重算 | 用 SIM wpilog 原生 REPLAY（`AKIT_LOG_PATH`）；逐帧对比 `Robot/Components` 坐标 | 与 SIM 同路径重算一致（合理浮点容差）；真值不作为控制 | PASS：源 971 次更新，回放 970 次，970 次可比对坐标差 0（末次 EOF 边界不重算） |
| FR-009 | 边界不回归 | 现有单元/集成测试 `./gradlew test` | CombatB/mock 仍不 commission；现有用例不回归 | PASS：62 测试 0 失败 0 skip；CombatB/mock commission 不变 |
| FR-010 | 真车设备验收（缺口） | 固件/端口/ID 一致、已标定 offset 未因拆装变化、禁用 0 输出/小范围前后横移转向/停车 | **本轮无授权实际部署/输出电压；交付报告标设备未验证** | 未验收：本轮非目标，无授权，报告标注缺口，不伪造已测 |

未验证项（明确，不预填通过）：

- 真车驱动：需固件/接线核实 + 用户授权，本轮不做（FR-010 验收缺口）。
- kA 在 native 内部是否实际生效：真车验证项，SIM 不声称。
- Windows/Linux AS GUI 跨平台：待平台验收。
- 实车 AdvantageScope 截图：待真车日志。

真实运行整条入口和实际 AdvantageScope 低/高截图才是验收，几何预览不能充数。真实硬件操作：本轮无。真车驱动另行记录具体对象、操作与用户授权。
