# 2026 → 2027 迁移记录

> 历史迁移记录。旧资产生成、配置 JSON 恢复、哈希和自建检查要求已由 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 替代，本文保留当时事实。

> 历史文档（2026-11-30 迁移记录）。记录从父工程 AdvantageKit6766 迁移到本起始工程时的约定；其中回放管线等实现细节后续有调整，以当前代码为准。

本轮以父目录 AdvantageKit6766 的 event-Houston 分支为只读参考，在当前工程实现 Java 25、WPILib alpha-8 起始代码。没有更改父工程。

| 范围 | 迁移后的约定 | 需要重新验证的外部条件 |
| --- | --- | --- |
| Commands | 保留 v2；显式 10 ms 输入/定位/调度顺序 | SystemCore 实际周期、DAQ、CAN 占用 |
| Phoenix | corvus 原生底盘 + 四轮目标 request；RawHeading 批次重算 | 固件、总线、偏置、Pigeon 安装、时间对齐 |
| 自动 | Choreo 生命周期 + 连续/停点策略，PathPlanner generator | 正式路径、负载/摩擦/极速、每台实车 |
| 视觉 | 多相机 PhotonVision / Limelight，逐帧时间质量与残差 | 相机端匹配版本、场地标签、内外参 |
| 双机器人 | 队号静态映射 profile，日志带完整标定 | 第二真实队号及各模块 commissioning |
| 灯效 | CANdle 原生动画与逻辑渲染，按来源/分区仲裁 | 实际灯带顺序、动画清理与掉线恢复 |

固定 vendor JSON 和 SHA256 在 `generation/vendors.lock.json`。2027 正式版升级应同时核对 Java/JNI、SystemCore ABI、相机端、Choreo schema 和日志时间单位，不把不同 vendor 前缀机械改成同一版本号。

原初始工程的 first.robot、RobotConfig、20 ms 周期和“仅 CTRE 位姿快照回放”文档已被当前契约替代。legacy 日志只能作诊断，不能声称支持新的完整定位重算。

参考一手来源保存在 [原调研](research.md)；具体实施依据见 `specs/` 下各任务记录。
