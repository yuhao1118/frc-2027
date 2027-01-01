# 验收安排

云端 Linux 与 Air macOS arm64、JDK 25、10 ms 主循环。依赖就绪后预计 2–4 分钟，首次下载另计。

1. 普通测试走 Commands v3 调度器、PathfindToPose、共享网格和真实轮组解算。覆盖途中改位置和朝向、障碍更新、丢目标、无路、取消和停稳。用已有固定点用例对照起步与安全边界。
2. 根项目 `./gradlew build :simChecks` 检查编译、桌面 JNI、普通回归和模拟驾驶输入。核对 JAR 只含一份 PathPlanner 类并保留源码和许可。
3. `./gradlew simAcceptance -Pscenario=pathfind-auto -Pworld=practice -Pcondition=avoid -Dfrc.sim.vision.streams=false` 用原有视觉绕障、净距和停车断言复核固定目标。移动终点用调度器测试验证，与实时物理场景分开报告。
