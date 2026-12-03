# 新机构模板

新机构拥有自己的 Subsystem、不可变模块配置（*Config）和 IO。真实与仿真设备通过模块 *Assembly 装配，回放 IO 留空，由 Logger 恢复输入；命令通过 requirement 获得资源。

实际示例源码见 [Mechanism.java.template](templates/Mechanism.java.template)，包含输入记录、健康/禁用保护和 SIM 响应，可复制后替换名称和 IO 实现。本次没有把未定义的赛季机构实例化进工程。

| 接入步骤 | 修改位置 | 完成条件 |
| --- | --- | --- |
| 1 · 定义参数和 IO | 新模块包、模块 *Config | 单位/标定状态明确，IO 只读传感器和写设备 |
| 2 · 装配 | 模块 *Assembly、RobotContainer | 只创建选中代号且 commissioning 的设备，REPLAY 不创建硬件 |
| 3 · 排周期 | beforeScheduler 的输入阶段 | 记录一次输入后再执行控制；不依赖 Subsystem 遍历顺序 |
| 4 · 命令与灯效 | 命令包、WithLights 装饰器 | end/interrupt 停止输出并释放自己的灯效句柄 |
| 5 · 验证 | 普通测试及模块闭环 | 禁用、断连、超时、接管和同日志回放可复现 |

需要的其他模块能力通过接口/供应者传入；机构 IO 不读取底盘、按钮或全局容器。目标、反馈和实际输出分别记录，进度完成不自动替代到位判断。

Config 用普通不可变 Java 数据，固定工厂不添加通用参数扫描或 JSON 往返。设备输入在 IO 边界检查一次；回放恢复原始输入，不恢复项目自定义配置。采用厂商代码生成时直接消费标准产物，不复制第二套硬件参数。
