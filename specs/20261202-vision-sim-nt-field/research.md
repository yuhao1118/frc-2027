# 一手源码依据

> 历史调研。源码依据保留，旧生成与自建检查入口以 [标准工具链 spec](../20261203-standard-toolchain-cleanup/spec.md) 为准，不作为现行操作要求。

## 版本与取证

本次当前代码基线为 f551e260ff5f3cfd6c80205cda1ba87a0b77ec27。Houston 比较对象是远端 event-Houston 的 dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7，2026-12-02 用 git ls-remote 核对。

交接时工作区有并行进行的视觉/定位改动。单标签 Solver 的三个分支没有变化；过滤已移除距离、照片/同步年龄、倾斜及定位残差门槛，并调整融合噪声和 REPLAY 场地装配。本文不把旧提交的过滤策略设为本任务要求。

PhotonVision 版本：dev-v2027.0.0-alpha-2-90-g36248706。库源码来自 Gradle 缓存中的对应 sources.jar，核对归档如下：

- 本机归档：`/Users/yuhao1118/.gradle/caches/modules-2/files-2.1/org.photonvision/photonlib-java/dev-v2027.0.0-alpha-2-90-g36248706/61fc5f0b771b61c3d259d549b784487398d2a485/photonlib-java-dev-v2027.0.0-alpha-2-90-g36248706-sources.jar`。
- SHA256：`7a1c2584c443f8d796ead755f0386db1b058fd54390f5c23e184a1d92c08b560`。

## 当前真实读取入口

以下为当前仓库完整类摘录，尚未进行 NT 仿真迁移。它每周期读一次未消费帧、调用共用 Solver，并用 PhotonCamera 的实际连接状态填写输入；它没有相机投影职责。

```java
// 有界读取 PhotonVision 未消费帧并交由共用解算器处理。
// 每台相机保留独立队列及连接状态，历史航向由定位提供。
package frc.robot.subsystems.vision;

import frc.robot.subsystems.vision.VisionConfig.Camera;
import java.util.Optional;
import java.util.function.DoubleFunction;
import org.photonvision.PhotonCamera;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation2d;

/** 排空全部未读帧，每个相机有显式队列上限；直产结构化观测，不经 Gson。 */
public final class VisionIOPhotonVision implements VisionIO {
  private final PhotonCamera camera;
  private final FrameObservation.Solver solver;
  private int dropped;

  public VisionIOPhotonVision(
      Camera config, Field field, DoubleFunction<Optional<Rotation2d>> heading) {
    camera = new PhotonCamera(config.name());
    solver = new FrameObservation.Solver(config, field, heading);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    var results = camera.getAllUnreadResults();
    int start = Math.max(0, results.size() - 32);
    dropped += start;
    var frames = new FrameObservation[Math.max(0, results.size() - start)];
    for (int i = start; i < results.size(); i++) {
      // 单相机 IO 本地索引恒为 0；多相机组合由 VisionIOGroup 偏移成全局索引。
      frames[i - start] = solver.solve(results.get(i));
    }
    inputs.frames = frames;
    inputs.cameras = new String[] {camera.getName()};
    inputs.connected = new boolean[] {camera.isConnected()};
    inputs.droppedFrames = dropped;
  }

  @Override
  public void close() {
    camera.close();
  }
}
```

## Houston 单标签与真值来源

- [RobotContainer 装配](https://github.com/ATOM-STORM-6766/AdvantageKit6766/blob/dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7/src/main/java/frc/robot/RobotContainer.java#L58)：相机 poseSupplier 为 drive::getPose。
- [Drive.getPose](https://github.com/ATOM-STORM-6766/AdvantageKit6766/blob/dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7/src/main/java/frc/robot/subsystems/drive/Drive.java#L304)：返回 poseEstimator.getEstimatedPosition；视觉写回同一个估计器。
- [相机模拟类](https://github.com/ATOM-STORM-6766/AdvantageKit6766/blob/dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7/src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVisionSim.java)：static VisionSystemSim，多台相机各自调用 update，再调用父类读取。
- [真实相机解算](https://github.com/ATOM-STORM-6766/AdvantageKit6766/blob/dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7/src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVision.java)：无 multitagResult 时取 result.targets.get(0)，计算 fieldToTarget.plus(cameraToTarget.inverse()).plus(robotToCamera.inverse())。
- [帧过滤与权重](https://github.com/ATOM-STORM-6766/AdvantageKit6766/blob/dbbac622ee3f46ec9aa9adb29ee2e17dcf1708d7/src/main/java/frc/robot/subsystems/vision/Vision.java)：单标签歧义阈值后，平移、航向一起发送；并未使用历史航向解算。

## 修订前单标签与航向语义

- [FrameObservation.Solver](../../src/main/java/frc/robot/subsystems/vision/FrameObservation.java)：联合解优先；有历史航向用 estimatePnpDistanceTrigSolvePose，无历史才用 estimateLowestAmbiguityPose。有历史但辅助失败不会再尝试最低歧义。
- [VisionAssembly](../../src/main/java/frc/robot/subsystems/vision/VisionAssembly.java)：航向依赖是 drive.localization()::sampleHeading；模拟投影位置是 sim.world 的曝光历史。
- [Localization](../../src/main/java/frc/robot/localization/Localization.java)：headingHistory 记录 fused.getEstimatedPosition().getRotation；非独立航向的 yaw 标准差设为 1e6。
- 修订前 Solver 在所有非 multitag 分支保留 independentHeading=false。LOWEST_AMBIGUITY 的航向来自视觉 PnP，但工程仍保守地不融合它；不能把这一行为误述为所有单标签都借用 IMU。

## 库内算法与显示接口

以下位置均对应上述固定归档内的 Java 源码行号；它们是 API 取证位置，不是新增实现文件。

- PhotonPoseEstimator.java:286–333：PNP_DISTANCE_TRIG_SOLVE 从最佳目标取 bestCameraToTarget 的长度，用目标 yaw/pitch 构造方向；旋转相机外参、投影到二维并按历史航向旋转。从标签场地位置减去该向量，再减去相机安装平移，得到 Pose2d。它不使用 PnP 旋转作为机器人航向。
- PhotonPoseEstimator.java:476–516：LOWEST_AMBIGUITY 遍历目标选最低有效歧义，再做已知标签位姿 × bestCameraToTarget 逆 × robotToCamera 逆。
- PhotonPoseEstimator.java:237–240：resetHeadingData 清空内部航向历史，再添加指定曝光时刻的航向。当前外部历史已经给出该时刻数据。
- VisionSystemSim.java:375–377：getDebugField 返回标准 Field2d；267–275：addAprilTags(Field) 注册 apriltag 目标。
- VisionSystemSim.java:395–453：update(Pose3d) 在空值分支发布标签/场地图后返回；非空分支自动消费相机调度时间、投影、发布并更新 cameras / visibleTargetPoses。因此两套生成不能同时启用。
- VisionSystemSim.java:81–84、406、453：构造键前缀 VisionSystemSim-<name>；Telemetry.log 发布 <前缀>/Sim Field。实际后端与 UI 路径属于实施验收，不把此源码键当成已验证的 NT 路径。
- PhotonCameraSim.java:687–718：submitProcessedFrame(result, receiveTimestamp) 发布原始结果、目标属性、内参、畸变和 heartbeat。receiveTimestamp 为 ns；result 内的曝光/发布元数据须由生产端保留。
- PhotonCamera.java:266–281：getAllUnreadResults 排空订阅变更，使用结果元数据时间，不用 NT 条目时间重建曝光。源码注释说明内部 FIFO 深度为 20；工程额外保留最近 32 帧不等于能缓存 32 个 NT 未读更新。
- PhotonCamera.java:473–489：isConnected 根据 heartbeat 变化和时间去抖。当前 sim 写死 connected=true 的方式将在迁移后移除。
- PhotonCameraSim.java:104–109：close 释放视频与 OpenCV 资源；PhotonCamera 句柄另由所有者关闭。

## 回放与文档差异

当前回放记录边界是 Solver 输出的 FrameObservation，经过 Logger.processInputs 后重新筛选、融合。SIM 改为原始结果经过 NT，不自动改变已有日志结构，也不让 REPLAY 重跑 Solver。

[logging.md](../../docs/reference/logging.md) 仍描述 CameraFrame JSON，与当前 VisionIO / AutoLog 结构化输入不符。本次实施须更正此处；不扩展到无关的模式身份与回放配置重构。

[坐标约定](../../docs/reference/coordinates-config.md) 要求相机与轮组时间同一 WPILib 秒基准；库用 ns 元数据，必须在 NT 往返测试中验证转换后仍满足此契约。

## 质量优先修订：输出指标取证

2026-12-02 用户新增原则：多标签优先；可靠完整单标签优先于历史航向辅助。上述修订前行为只作为代码比较依据，执行目标以 spec 第 2.4–2.5 节为准。

本轮工作区已包含并行视觉简化任务的提交，读取时 HEAD 为 deb33c18a2e0255b0a0c6c428d8f8f997b73db39。本任务只修改本目录文档，不恢复并行任务删除的定位残差/快转门槛。

质量指标来自与 photonlib 同版本的 photontargeting-java sources.jar：

- 归档：`/Users/yuhao1118/.gradle/caches/modules-2/files-2.1/org.photonvision/photontargeting-java/dev-v2027.0.0-alpha-2-90-g36248706/960edf36694e20e8fa083111543f239151881feb/photontargeting-java-dev-v2027.0.0-alpha-2-90-g36248706-sources.jar`。
- SHA256：`b4972e1d15c3b11bbdc19aecf1f086dba969bf9dec20342e69d5e9779cf04d02`。

- PhotonTrackedTarget.java:170–179：getPoseAmbiguity 是最佳/备选解的重投影误差比，范围 0–1；-1 无效。注释提示 >0.2 时歧义较大，不定义为概率或模糊度。
- PhotonTrackedTarget.java:39–40、129–136：getArea 返回图像面积百分比 0–100；不是 m²，也不是 0–1 概率。
- PhotonTrackedTarget.java:191–208：AprilTag 检测角点有已知排列顺序；结合相机内参、畸变与标签模型可另行投影比较，消息本身不输出模糊度。
- PhotonTrackedTarget.java:48–61：objDetectConf 对应物体检测；单标签保存 best/alternate 变换与 poseAmbiguity，没有 bestReprojErr / altReprojErr 字段。
- PnpResult.java:44–57：PnpResult 有绝对像素重投影误差；MultiTargetPNPResult.java:32–35 携带此结构。这不表示单标签 PhotonTrackedTarget 也携带相同误差字段。
- photonlib 的 PhotonCameraSim.java:516–550：单标签内部得到 PnpResult，但构造 PhotonTrackedTarget 时只传 best/alt/ambiguity 与图像角点/面积，未传两项绝对像素误差。
- FrameObservation.Solver 当前用 Math.max(0, getPoseAmbiguity()) 记录歧义，且当前统一 WeakSingleTag 拒绝高歧义单标签。新策略必须保留无效状态，并区分完整 PnP 的质量选择和辅助解的可用性，否则出现“未知当优质”或“刚降级又整帧拒绝”。
- 当前 independentHeading 决定 VisionObservation.hasHeading，Localization 据此决定 yaw 权重。新可靠完整单标签要标 true，否则虽然选了完整解，视觉航向仍被丢弃。

本轮只要求使用既有 PnP 与航向辅助方法并增加质量选择，不实现新的数值求解器。用户已确定仅用 ambiguity 阈值（默认 0.2）；距离用于连续融合降权，area 作诊断。不再保留距离切换或多规则选型任务。
