# 测试计划 r1

- 使用 C:\Users\Public\wpilib\2027_alpha7\jdk 作为 JAVA_HOME。先运行 `.\gradlew.bat test --tests "*Power*" --tests "*DriveTest"`，再运行 `.\gradlew.bat build`，检查格式和回归。
- 迁移源分配用例，覆盖空集、零请求、同级比例、优先级、不同底线和预算不足。以 10 ms 假时钟验证短暂异常、连续低压、过流、危急抢占及两级恢复中断。
- 注入 IO 验证断连、无有效电压、每周期单次读取；底盘正常输出不变，危急满载比例 0.7，禁用及定位异常仍停车。
- SIM 采集日志，REPLAY 对照相同原始输入的状态、预算和缩放；旧日志缺字段验证兼容路径。分别记录普通测试、SIM、REPLAY 结果。实车不运行，型号、地址和阈值留待现场核验。
