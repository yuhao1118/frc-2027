# 实施计划与完成证据

用户已批准根目录 starter plan。实施按依赖/装配、采样/融合、控制/自动、辅助/灯效、闭环/回放、交付文档顺序推进；细节以 [批准方案](../../2027-starter-plan.md) 为准。

| 阶段 | 实施产物 | 验证入口 |
| --- | --- | --- |
| 依赖与身份 | alpha-8、vendor 固定、profile/IOFactory、生成来源 | build / verify_assets / packageSystemCore |
| 采样与定位 | 原始批次、相机帧、历史、SE(2) 预测 | 普通测试 / native replay |
| 控制与自动 | generator、Choreo、到点/朝向、SysId | 普通测试 / 300 次 validateSeason |
| 灯效 | CANdle / Sim、任务仲裁、装饰器 | 普通测试 / 完整 Robot 仿真 |
| 交付 | 架构、导航、模板、日志分析、布局、数据图 | 报告 / 文档双轮复查 / 最终构建 |

运行结果与待设备验收项统一记录在 report；tasks 不用“已实现”替代“已验证”。
