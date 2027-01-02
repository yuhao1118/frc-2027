# 验收安排

云端 Linux 与 Air macOS arm64、JDK 25、10 ms 主循环。依赖就绪后预计 2–4 分钟，首次下载另计。

1. 普通测试走 Commands v3 调度器、PathfindToPose、共享网格和真实轮组解算。覆盖途中改位置和朝向、障碍更新、来源保留或撤销目标、无路、条件取消和到达后不再采样。复核固定起步、配置锁、四个命令的带单位容差、直驱保持和接近点互斥。
2. 根项目 `./gradlew build :simChecks` 检查编译、桌面 JNI、普通回归和模拟驾驶输入。核对 JAR 只含一份 PathPlanner 类并保留源码和许可。
3. `./gradlew simAcceptance -Pscenario=pathfind-auto -Pworld=practice -Pcondition=avoid -Dfrc.sim.vision.streams=false` 用原有视觉绕障、净距和停车断言复核固定目标。用 `pathfind-cycle` 的 `pickup` 验证近场目标输入。另在隔离副本验证视觉滚动球、移动障碍与到位后升降，实验场景不进入生产目录。
