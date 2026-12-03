# 视觉修复验收

> 历史验收。这里的成绩只对应当时代码；取证工具已清理，原始日志与截图保留。当前入口见 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md)。

标签日志修复与用户追加的场地装配调整已实施。普通测试、最终版本的三维界面和新格式回放均有对应证据。
每台相机独立输出完整标签位姿；estimatedRobot 及其显示依赖已删除，视觉直接使用容器装配的原生 Field。

## 1 普通验证

最终执行 `./gradlew spotlessApply build`：51 个普通测试全部通过，Spotless、Checkstyle 和 97 个 Java 文件的中文说明/import 检查通过。
此前标签修复阶段的视觉专项测试及完整构建也通过；三个生产测试/构建命令均无失败。

新增输入测试覆盖最新帧、无新帧保持、最后空帧与断连清空、未知 ID 筛除、重复 ID 去重、嵌套相机偏移和 AutoLog 往返。场地测试保留布局中的完整三维位姿，验证实际尺寸边界与镜像。

独立检查器通过 Logger 的实际数据接收器验证：NoSolution 帧仍输出检测标签；两相机可同时显示同一标签；清空左相机后右相机保持；随后全部清空。对输出 Pose3d 整体比较，包含高度和旋转。

该诊断工具在准备阶段有包路径、source launcher 类加载及已移除 robotInit API 等错误，完成编译后通过；未修改生产代码或厂商库规避检查。最终构建与输出证据在 [.trae 验证目录](../../.trae/verification/vision-target/)。

## 2 最终 SIM

最终代码通过保存的 Real DS 入口启动一次，DS 地址为 127.0.0.1，全程 Disabled：

```sh
HALSIM_EXTENSIONS="$PWD/build/jni/release/libhalsim_ds_socket.dylib" \
  ./gradlew run -Dfrc.sim.pose=2,2,0
```

独立 NT 订阅取得三个输出。前左 ID 为 18、25、26、27，z=1.12395 m；前右 ID 28，z=0.889 m；后相机 ID 29、30，z=0.55245 m。TagCameraIndices 为 0、0、0、0、1、2、2，FusedPose 存在，estimatedRobot 不存在。

AdvantageScope 中三台相机分别挂为 Vision Target，绿线终点位于标签高度。实际关闭前右相机子项后，其行变灰，另外两组线保持；恢复后该子项重新显示。原二维目标没有加入识别线列表。

![三台相机独立的三维标签输出](../../.trae/verification/vision-target/three-camera-targets.jpg)

![关闭前右相机显示，其他相机保持](../../.trae/verification/vision-target/front-right-hidden.jpg)

本次最终 SIM 只验收静止姿态的视觉显示；没有复跑自动路线或手动驾驶。周期超时告警仍出现，视频开关等原桌面问题未纳入本修复。

## 3 新格式回放

最终 SIM 新日志为 `logs/akit_26-12-03_17-07-12.wpilog`。停掉 SIM 后，原生 REPLAY 执行一次并正常完成：

```sh
env -u HALSIM_EXTENSIONS \
  AKIT_LOG_PATH="$PWD/logs/akit_26-12-03_17-07-12.wpilog" ./gradlew run
```

比较工具先核对记录的 Cameras、Frames、TagIds、TagCameraIndices，再按同一原生记录时刻比较 RealOutputs 与 ReplayOutputs。39,473 个有效输入周期、118,419 组相机输出字节一致；276,304 个标签位姿与共享布局一致，差异为 0。三个初始空相机输出也保持一致。

停止 SIM 时最后一条记录未写完。原日志保留不改，分析副本仅去掉末尾 111 字节的不完整记录；原生回放自然结束于完整周期。Logger 启动时另有一个尚无视觉输入的周期，不进入输入输出比较。

日志分析共三次：第一次发现不完整末条，第二次发现比较器把启动 Timestamp 当成已有视觉输入，按实际记录时刻与输入起点修正后通过。原生回放本身一次成功，不增加生产兼容或错误补值逻辑。

## 4 范围与复查

实车相机、CAN、手柄及不同平台 JNI 未执行；本次没有提交、推送或部署。SIM 已停止，REPLAY 正常退出，DS 保持 Disabled。

文档检查覆盖 20 份活跃文档和三个仪表盘 schema；两份任务均维护六份开发文档。第一轮复查统一 VisionField 删除后的模型与调用说明；第二轮按首次接手者视角区分输入、布局、计算输出，补充路线资源仍需重制及截尾比较边界。

形态扫描候选中的代码名称、简短表格和两层标题服务于工程验收；不为短 spec 扩展三级章节或装饰。图片直接使用本次界面截图，未将普通测试写成实车通过。

## 5 证据索引

- [实施范围](spec.md)、[场地调整报告](../20261203-field-assembly/report.md)。
- [构建日志](../../.trae/verification/vision-target/build-final.log)、[输出检查](../../.trae/verification/vision-target/outputs-final.log)、[SIM 日志](../../.trae/verification/vision-target/sim-final.log)、[REPLAY 日志](../../.trae/verification/vision-target/replay-run-final.log)。
- [NT 数值](../../.trae/verification/vision-target/nt-final.json)、[回放比较结果](../../.trae/verification/vision-target/replay-final.json)、[逐周期比较日志](../../.trae/verification/vision-target/replay-compare-final.log)、[截尾范围](../../.trae/verification/vision-target/log-tail-final.json)。
- 原日志 SHA256：`d698d4105f6c2d8b834747312ae14e6e21d3ea300d97731c60e8f1dfcf79f6ff`。
- 重算日志 SHA256：`5ced898b64f64ed17734e46537de122167e176e5b1a28da98676c49b8c3846d5`。
- 分析副本 SHA256：`26934249052d36640d3475e3d05c029da831840fd4c1564486f67ca6f4dbe28f`。
