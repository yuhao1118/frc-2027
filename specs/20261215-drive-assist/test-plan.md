# 测试计划 · r1

| ID | 操作 | 预期 |
|---|---|---|
| D1 | FieldTest 输入代价相同、刚好差余量、超过余量、两候选来回抖动，运行中改变供应者 | 仅显著改善可换。按下后保持原目标。单点无候选时行为不抖 |
| D2 | 蓝、红、90°、±π、d=0、距终点不足 d、越界、预对位超时 | 局部后退方向正确，换边一次，不回头追预点。越界/超时无后续动作 |
| D2 | 在接近阈值处来回扰动，最后稳定，在保持中偏移 | 切换一次，无速度突变，只有最终稳定触发 atGoal，偏离清除 |
| D3 | DriverIOGamepadTest 与 DriveAssistTest 输入正反纵向、车头和目标相差 90°、红方、机器人坐标、重置驾驶参考、慢速 | 控制投影正确，纵向通行不触发接管，横向校正有界，OnLine 不表示到点 |
| D4 | RobotContainerTest 同按冲突、释放高优先级、人工接管、无联盟、断连重连、禁用再使能、定位过期 | 停车与租期释放，需新按键，无重复调度或意外恢复 |

实施后用 ./gradlew test --tests '*FieldTest' --tests '*DriveAssistTest' --tests '*DriverIOGamepadTest' --tests '*RobotContainerTest'，再 ./gradlew spotlessCheck build。按标准 SIM 场景在已连接 DS 和手柄的桌面验证两侧与接管，观察目标、实际位姿、速度和灯效。新旧日志分别经 AKIT_LOG_PATH 原生回放，核对新增键缺省、输入与结果。桌面执行结果与未测项见 [验收记录](report.md)。

D3 补充检查。DriveAssistTest 验证正反向角速度上限、单拍加减速和回到零时不越界。用相同源日志回放比较底盘和辅助输出。
