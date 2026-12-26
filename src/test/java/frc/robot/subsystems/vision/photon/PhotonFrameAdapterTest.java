// 验证多标签、自由朝向单标签、历史约束解和后续回退顺序。
// 用构造的 PhotonPipelineResult 直接驱动 PhotonFrameAdapter，独立检查策略与航向语义。
package frc.robot.subsystems.vision.photon;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.field.FieldGeometry;
import frc.robot.lib.vision.AprilTagSolution.Status;
import frc.robot.subsystems.vision.VisionConfig;
import frc.robot.subsystems.vision.VisionConfig.Camera;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIO.CameraFrame;
import frc.robot.subsystems.vision.photon.PhotonFrameAdapter.CameraCalibration;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.TreeSet;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Supplier;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.photonvision.PhotonCamera;
import org.photonvision.estimation.OpenCVHelp;
import org.photonvision.estimation.RotTrlTransform3d;
import org.photonvision.estimation.TargetModel;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineMetadata;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.PnpResult;
import org.photonvision.targeting.TargetCorner;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.numbers.N8;
import org.wpilib.math.util.Nat;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.util.runtime.RuntimeLoader;
import org.wpilib.vision.camera.OpenCvLoader;

class PhotonFrameAdapterTest {
  // Constrained SolvePnP 依赖 photontargetingJNI（含 OpenCV/apriltag）；HAL.initialize() 不加载这些。
  // 标准构建已提取 native 到 build/jni/release，RuntimeLoader 从 java.library.path 加载。
  // 直接加载：缺库时测试失败而非静默跳过。

  @BeforeAll
  static void hal() throws Exception {
    assertTrue(HAL.initialize());
    RuntimeLoader.loadLibrary("opencv_java4130");
    OpenCvLoader.forceStaticLoad();
    RuntimeLoader.loadLibrary("apriltagjni");
    RuntimeLoader.loadLibrary("photontargetingJNI");
  }

  private static final List<TargetCorner> CORNERS =
      List.of(
          new TargetCorner(0, 0),
          new TargetCorner(1, 0),
          new TargetCorner(1, 1),
          new TargetCorner(0, 1));

  // 测试用内参（与 native probe 相同的 PhotonVision 官方测试值）。
  private static final Matrix<N3, N3> CAMERA_MAT =
      MatBuilder.fill(Nat.N3(), Nat.N3(), 399.375, 0, 319.5, 0, 399.16666666666674, 239.5, 0, 0, 1);
  private static final Matrix<N8, N1> DIST = VecBuilder.fill(0, 0, 0, 0, 0, 0, 0, 0);
  private static final CameraCalibration CALIBRATION = new CameraCalibration(CAMERA_MAT, DIST);

  // 无内参回调，用于跳过 Constrained、测试后续回退分支。
  private static Supplier<Optional<CameraCalibration>> noCalibration() {
    return () -> Optional.empty();
  }

  // 真实 PhotonCamera 子类：隔离 NetworkTableInstance，仅替换 getAllUnreadResults/isConnected，
  // 保留真实 getCameraMatrix/getDistCoeffs 的 NT 订阅，用于 IO 边界测试。
  private static final class CameraQueue extends PhotonCamera {
    private List<PhotonPipelineResult> unread = List.of();
    private boolean connected = true;

    CameraQueue(NetworkTableInstance nt, String name) {
      super(nt, name);
    }

    @Override
    public List<PhotonPipelineResult> getAllUnreadResults() {
      var results = unread;
      unread = List.of();
      return results;
    }

    @Override
    public boolean isConnected() {
      return connected;
    }
  }

  private static Field loadField() {
    // 投影用例的固定拍摄位置和标签编号取自 2026 Welded。
    return Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
  }

  // 构造单标签：给定 ID、歧义与相机到标签的变换；yaw/pitch 为 0，距离取变换平移长度。
  private static PhotonTrackedTarget target(int id, double ambiguity, Transform3d cameraToTarget) {
    return new PhotonTrackedTarget(
        0, 0, 1, 0, id, -1, -1f, cameraToTarget, cameraToTarget, ambiguity, CORNERS, CORNERS);
  }

  private static PhotonPipelineResult result(double time, PhotonTrackedTarget... targets) {
    long nanos = Math.round(time * 1e9);
    return new PhotonPipelineResult(
        new PhotonPipelineMetadata(nanos, nanos, 1, 0), List.of(targets), Optional.empty());
  }

  // 构造带真实 MultiTargetPNPResult 的 PhotonPipelineResult：best 为场地→相机 Transform3d，
  // 由合法 robotPose 与相机外参推得；官方 estimateCoprocMultiTagPose 仅读 best 再减 robotToCamera，
  // targetsUsed=原 result.targets，不重算角点。ids 列表与 targets 顺序对应。
  private static PhotonPipelineResult multiTagResult(
      Field field,
      Camera camera,
      double time,
      Pose3d robotPose,
      List<PhotonTrackedTarget> targets) {
    long nanos = Math.round(time * 1e9);
    var fieldToCamera = robotPose.transformBy(camera.robotToCamera());
    var best = new Transform3d(fieldToCamera.getTranslation(), fieldToCamera.getRotation());
    var ids = new ArrayList<Short>();
    for (var t : targets) {
      ids.add((short) t.getFiducialId());
    }
    var multi = new MultiTargetPNPResult(new PnpResult(best, 0.0), ids);
    return new PhotonPipelineResult(
        new PhotonPipelineMetadata(nanos, nanos, 1, 0), targets, Optional.of(multi));
  }

  // 从指定机器人位姿投影一组标签，返回与几何一致的目标列表；用于 MultiTag 测试。
  private static List<PhotonTrackedTarget> projectTagsFromPose(
      Field field, Camera camera, double ambiguity, Pose3d robotPose, double yaw, int... tagIds) {
    var targets = new ArrayList<PhotonTrackedTarget>();
    for (int id : tagIds) {
      var scene = projectTagFromPose(field, camera, id, ambiguity, robotPose, yaw);
      assertNotNull(scene, "Tag " + id + " must be projectable from " + robotPose);
      targets.add(scene.target());
    }
    return targets;
  }

  // 投影场景：把标签场地位姿经相机内参投影成像素角点，构造与几何一致的 PhotonTrackedTarget。
  private static ProjectedScene projectFacing(
      Field field, Camera camera, int tagId, double ambiguity, double distance) {
    var tagPose = field.getTagPose(tagId).orElseThrow();
    // 标签外法线（+X 绕标签旋转），机器人位于法线方向 distance 处。
    var normal = new Translation3d(1, 0, 0).rotateBy(tagPose.getRotation());
    var robotPos = tagPose.getTranslation().plus(normal.times(distance));
    var toTag = tagPose.getTranslation().minus(robotPos);
    double yaw = Math.atan2(toTag.getY(), toTag.getX());
    var robotPose = new Pose3d(robotPos.getX(), robotPos.getY(), 0, new Rotation3d(0, 0, yaw));
    return projectTagFromPose(field, camera, tagId, ambiguity, robotPose, yaw);
  }

  // 从指定机器人位姿投影单个标签到像素角点；返回含目标、机器人位姿与航向的场景。
  static ProjectedScene projectTagFromPose(
      Field field, Camera camera, int tagId, double ambiguity, Pose3d robotPose, double yaw) {
    var tagPose = field.getTagPose(tagId).orElseThrow();
    var cameraPose = robotPose.transformBy(camera.robotToCamera());
    var camRt = RotTrlTransform3d.makeRelativeTo(cameraPose);
    var tagFieldVerts = TargetModel.kAprilTag36h11.getFieldVertices(tagPose);
    var imagePoints = OpenCVHelp.projectPoints(CAMERA_MAT, DIST, camRt, tagFieldVerts);
    var camToTag = new Transform3d(cameraPose, tagPose);
    if (camToTag.getX() <= 0) {
      return null;
    }
    for (var p : imagePoints) {
      if (p.x < 0 || p.x > 640 || p.y < 0 || p.y > 480) {
        return null;
      }
    }
    var corners = OpenCVHelp.pointsToCorners(imagePoints);
    var projected =
        new PhotonTrackedTarget(
            0, 0, 1, 0, tagId, -1, -1f, camToTag, camToTag, ambiguity, corners, corners);
    return new ProjectedScene(projected, robotPose, yaw);
  }

  // 从同一机器人位姿投影两个相邻标签，用于双标签 Constrained 与 MultiTag 测试。
  // 机器人在两标签中点前方 distance 处面朝标签墙；返回两目标与真实航向。
  static TwoTagScene projectTwoTagsFacing(
      Field field, Camera camera, int id1, int id2, double ambiguity, double distance) {
    var p1 = field.getTagPose(id1).orElseThrow();
    var p2 = field.getTagPose(id2).orElseThrow();
    var mid = p1.getTranslation().plus(p2.getTranslation()).div(2);
    // 标签墙法线方向（+X 绕标签旋转取平均近似）。
    var normal = new Translation3d(1, 0, 0).rotateBy(p1.getRotation());
    var robotPos = mid.plus(normal.times(distance));
    var toMid = mid.minus(robotPos);
    double yaw = Math.atan2(toMid.getY(), toMid.getX());
    var robotPose = new Pose3d(robotPos.getX(), robotPos.getY(), 0, new Rotation3d(0, 0, yaw));
    var s1 = projectTagFromPose(field, camera, id1, ambiguity, robotPose, yaw);
    var s2 = projectTagFromPose(field, camera, id2, ambiguity, robotPose, yaw);
    if (s1 == null || s2 == null) {
      return null;
    }
    return new TwoTagScene(s1.target, s2.target, robotPose, yaw);
  }

  // 遍历所有标签对与多组距离，找到第一个双标签均可投影的场景。
  static TwoTagScene findTwoTagScene(Field field, Camera camera, double ambiguity) {
    var ids = new ArrayList<>(new TreeSet<>(FieldGeometry.tagIds(field)));
    for (int i = 0; i < ids.size(); i++) {
      for (int j = i + 1; j < ids.size(); j++) {
        for (double dist = 1.5; dist <= 5.0; dist += 0.5) {
          var scene = projectTwoTagsFacing(field, camera, ids.get(i), ids.get(j), ambiguity, dist);
          if (scene != null) {
            return scene;
          }
        }
      }
    }
    return null;
  }

  // 遍历场地标签，找到第一个可投影为有效场景的标签。
  private static ProjectedScene findScene(
      Field field, Camera camera, double ambiguity, double distance) {
    for (int id : new TreeSet<>(FieldGeometry.tagIds(field))) {
      var scene = projectFacing(field, camera, id, ambiguity, distance);
      if (scene != null) {
        return scene;
      }
    }
    return null;
  }

  // 找到机器人真实航向接近 ±π 的可投影场景，用于 ±π 边界测试。
  private static ProjectedScene findSceneNearPi(
      Field field, Camera camera, double ambiguity, double distance) {
    for (int id : new TreeSet<>(FieldGeometry.tagIds(field))) {
      var scene = projectFacing(field, camera, id, ambiguity, distance);
      if (scene != null && Math.abs(Math.abs(scene.yaw) - Math.PI) < 0.05) {
        return scene;
      }
    }
    return null;
  }

  private record ProjectedScene(PhotonTrackedTarget target, Pose3d robotPose, double yaw) {}

  record TwoTagScene(
      PhotonTrackedTarget target1, PhotonTrackedTarget target2, Pose3d robotPose, double yaw) {}

  // 协调者按 alpha8 welded2026 布局核实：Tag3/4 同朝向相邻墙，robotPose=(9.3118646,4.2124376,0,yaw0)
  // 距离 2m，两 Tag 角点均在 640×480；2.5～4m 同样可投影。不扫描 1/2 制造无效场景。
  private static final Pose3d MULTI_TAG_ROBOT_POSE =
      new Pose3d(9.3118646, 4.2124376, 0, new Rotation3d(0, 0, 0));
  private static final double MULTI_TAG_YAW = 0.0;

  @Test
  void reliableSingleTagUsedBeforeHeadingAssist() throws Exception {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    // 历史航向与视觉解不同：可靠单标签仍用完整视觉位姿，不进入辅助分支。
    var heading = new AtomicReference<>(new Rotation2d(1.0));
    var adapter =
        new PhotonFrameAdapter(camera, field, t -> Optional.of(heading.get()), noCalibration());
    var frame =
        adapter.toFrame(
            result(
                1.0,
                target(1, .05, new Transform3d(new Translation3d(2, 0, 0), new Rotation3d()))));
    assertEquals("SINGLE_TAG_PNP", frame.method());
    assertTrue(frame.measurement().solution().independentHeading());
    assertEquals(1, frame.measurement().solution().tagCount());
    assertEquals(.05, frame.measurement().solution().ambiguity(), 1e-9);
  }

  @Test
  void highAmbiguityFallsBackToHeadingAssistOnlyWithHistory() throws Exception {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());

    // 有曝光历史航向：完整 PnP 不可靠，降级到辅助，仅融合平移。
    var withHistory =
        new PhotonFrameAdapter(
            camera, field, t -> Optional.of(new Rotation2d(.2)), noCalibration());
    var assisted = withHistory.toFrame(result(1.0, target(1, .5, trf)));
    assertEquals("HEADING_ASSISTED_SINGLE_TAG", assisted.method());
    assertFalse(assisted.measurement().solution().independentHeading());

    // 无历史航向：不兜底接受弱 PnP，也不产生仅含历史航向的视觉帧。
    var noHistory = new PhotonFrameAdapter(camera, field, t -> Optional.empty(), noCalibration());
    var none = noHistory.toFrame(result(1.0, target(1, .5, trf)));
    assertEquals("NO_SOLUTION", none.method());
    assertEquals(0, none.measurement().solution().tagCount());
  }

  @Test
  void invalidAmbiguityIsNotTreatedAsReliable() throws Exception {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());

    // ambiguity=-1 不通过 Math.max(0,·) 变成可靠；无历史时无解。
    var noHistory = new PhotonFrameAdapter(camera, field, t -> Optional.empty(), noCalibration());
    assertEquals("NO_SOLUTION", noHistory.toFrame(result(1.0, target(1, -1, trf))).method());

    // 几何数据可用 + 历史航向可用时仍允许辅助（缺失质量指标不阻止辅助）。
    var withHistory =
        new PhotonFrameAdapter(
            camera, field, t -> Optional.of(new Rotation2d(.1)), noCalibration());
    var assisted = withHistory.toFrame(result(1.0, target(1, -1, trf)));
    assertEquals("HEADING_ASSISTED_SINGLE_TAG", assisted.method());
    assertFalse(assisted.measurement().solution().independentHeading());
  }

  @Test
  void picksLowestAmbiguityReliableTagAndBreaksTiesByTagId() throws Exception {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    // 无历史，迫使走可靠单标签分支；两个标签歧义不同，选较低者。
    var adapter = new PhotonFrameAdapter(camera, field, t -> Optional.empty(), noCalibration());
    var lower =
        adapter.toFrame(
            result(
                1.0,
                target(1, .1, new Transform3d(new Translation3d(2, 0, 0), new Rotation3d())),
                target(2, .05, new Transform3d(new Translation3d(2, 0, 0), new Rotation3d()))));
    assertEquals("SINGLE_TAG_PNP", lower.method());
    // 记录的歧义对应被选中的标签 2（0.05），不是列表首项标签 1。
    assertEquals(.05, lower.measurement().solution().ambiguity(), 1e-9);

    // 并列歧义按标签 ID 升序：标签 1 与 2 同为 0.05，选标签 1。两标签场地位姿不同，
    // 解算位姿更接近标签 1 的期望解（用与 Solver 相同的变换公式计算期望位姿）。
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());
    var tied = adapter.toFrame(result(1.0, target(2, .05, trf), target(1, .05, trf)));
    assertEquals("SINGLE_TAG_PNP", tied.method());
    assertEquals(.05, tied.measurement().solution().ambiguity(), 1e-9);
    var expectedFor1 = expectedSingleTagPose(field, camera, 1, trf);
    var expectedFor2 = expectedSingleTagPose(field, camera, 2, trf);
    assertTrue(
        poseDistance(tied, expectedFor1) < poseDistance(tied, expectedFor2),
        "Tie should pick lower tag ID (1), matching tag 1's expected pose");
  }

  // 用与 Solver 相同的公式计算某标签的完整单标签解算位姿，供选标签验证。
  private static Pose3d expectedSingleTagPose(
      Field field, Camera camera, int id, Transform3d cameraToTarget) {
    return field
        .getTagPose(id)
        .orElseThrow()
        .transformBy(cameraToTarget.inverse())
        .transformBy(camera.robotToCamera().inverse());
  }

  private static double poseDistance(CameraFrame f, Pose3d p) {
    return Math.hypot(
        f.measurement().solution().x() - p.getX(), f.measurement().solution().y() - p.getY());
  }

  @Test
  void headingAssistUsesExposureTimeHeadingNotCurrent() throws Exception {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());
    // 曝光时刻 t=1.0 返回航向 A，其它时刻返回不同航向；辅助应取曝光时刻的 A。
    var adapter =
        new PhotonFrameAdapter(
            camera,
            field,
            t -> {
              double radians = (t >= .999 && t <= 1.001) ? .3 : .9;
              return Optional.of(new Rotation2d(radians));
            },
            noCalibration());
    var frame = adapter.toFrame(result(1.0, target(1, .5, trf)));
    assertEquals("HEADING_ASSISTED_SINGLE_TAG", frame.method());
    assertFalse(frame.measurement().solution().independentHeading());
    // 辅助 yaw 取曝光历史航向（0.3 rad），不是其它时刻的 0.9。
    assertEquals(.3, frame.measurement().solution().yaw(), 1e-6);
  }

  @Test
  void clearSingleTagCorrectsBiasedHeading() {
    var field = loadField();
    var camera = VisionConfig.combatA().cameras().get(0);
    var scene = findScene(field, camera, .05, 2.5);
    var adapter =
        new PhotonFrameAdapter(
            camera,
            field,
            t -> Optional.of(new Rotation2d(scene.yaw() + Math.toRadians(5))),
            () -> Optional.of(CALIBRATION));

    var frame = adapter.toFrame(result(1.0, scene.target()));
    assertEquals("FREE_HEADING_SINGLE_TAG", frame.method());
    assertTrue(frame.measurement().solution().independentHeading());
    assertTrue(poseDistance(frame, scene.robotPose()) < .01);
    assertEquals(
        0,
        new Rotation2d(frame.measurement().solution().yaw())
            .minus(new Rotation2d(scene.yaw()))
            .getDegrees(),
        .5);
  }

  private static PhotonTrackedTarget withDetection(
      PhotonTrackedTarget tag, double area, List<TargetCorner> corners, Transform3d cameraToTag) {
    return new PhotonTrackedTarget(
        0,
        0,
        area,
        0,
        tag.getFiducialId(),
        -1,
        -1f,
        cameraToTag,
        cameraToTag,
        tag.getPoseAmbiguity(),
        tag.getMinAreaRectCorners(),
        corners);
  }

  @Test
  void freeHeadingUsesCornersAndFallsBackToQualifiedPnpWithoutHistory() {
    var field = loadField();
    var camera = VisionConfig.combatA().cameras().getFirst();
    var scene = findScene(field, camera, .10, 2.5);
    var tag = scene.target();
    var calibration = new AtomicReference<>(Optional.of(CALIBRATION));
    var adapter = new PhotonFrameAdapter(camera, field, t -> fail("不能借历史航向"), calibration::get);

    // 保持理想角点，单独挪动初值。自由解应能修正 4 cm 的偏差，超过一致性范围则保留原 PnP。
    var smallOffset =
        tag.getBestCameraToTarget().plus(new Transform3d(.04, 0, 0, new Rotation3d()));
    var clear = withDetection(tag, .20, tag.getDetectedCorners(), smallOffset);
    var solved = adapter.toFrame(result(1, clear));
    assertEquals("FREE_HEADING_SINGLE_TAG", solved.method());
    assertTrue(poseDistance(solved, scene.robotPose()) < .02, solved.toString());

    var largeOffset =
        tag.getBestCameraToTarget().plus(new Transform3d(.23, 0, 0, new Rotation3d()));
    var inconsistent = withDetection(tag, .2, tag.getDetectedCorners(), largeOffset);
    var fallback = adapter.toFrame(result(1.1, inconsistent));
    assertEquals("QUALIFIED_SINGLE_TAG_PNP", fallback.method());
    assertEquals(.23, poseDistance(fallback, scene.robotPose()), 1e-5);

    calibration.set(Optional.empty());
    var noMatrix = adapter.toFrame(result(1.2, clear));
    assertEquals("QUALIFIED_SINGLE_TAG_PNP", noMatrix.method());
    assertTrue(noMatrix.measurement().solution().independentHeading());
    assertEquals(.04, poseDistance(noMatrix, scene.robotPose()), 1e-5);
  }

  @Test
  void ordinaryPnpCannotClaimSingleTagQualityFromAmbiguityAlone() {
    var field = loadField();
    var camera = VisionConfig.combatA().cameras().getFirst();
    var adapter = new PhotonFrameAdapter(camera, field, t -> Optional.empty(), noCalibration());
    var scene = findScene(field, camera, .05, 2.5);
    var tag = scene.target();
    var corners = tag.getDetectedCorners();
    var transform = tag.getBestCameraToTarget();
    var repeated = List.of(corners.getFirst(), corners.getFirst(), corners.get(2), corners.get(3));
    var crossed = List.of(corners.getFirst(), corners.get(2), corners.get(1), corners.get(3));
    for (var weak :
        List.of(
            withDetection(tag, .19, corners, transform),
            withDetection(tag, Double.NaN, corners, transform),
            withDetection(tag, Double.POSITIVE_INFINITY, corners, transform),
            withDetection(tag, 1, repeated, transform),
            withDetection(tag, 1, crossed, transform),
            findScene(field, camera, .101, 2.5).target(),
            findScene(field, camera, .05, 3.0).target())) {
      assertEquals("SINGLE_TAG_PNP", adapter.toFrame(result(1, weak)).method());
    }

    // 让 PnP 反推到悬空或倾斜的车身，即便歧义很小也不授予资格。
    var fieldToTag = field.getTagPose(tag.getFiducialId()).orElseThrow();
    for (var change :
        List.of(
            new Transform3d(0, 0, .21, new Rotation3d()),
            new Transform3d(0, 0, 0, new Rotation3d(.27, 0, 0)),
            new Transform3d(0, 0, 0, new Rotation3d(0, .27, 0)))) {
      var cameraPose = scene.robotPose().transformBy(change).transformBy(camera.robotToCamera());
      var tilted = withDetection(tag, 1, corners, new Transform3d(cameraPose, fieldToTag));
      assertEquals("SINGLE_TAG_PNP", adapter.toFrame(result(1, tilted)).method());
    }
    assertEquals(
        "SINGLE_TAG_PNP", adapter.toFrame(result(1, tag, target(999, .1, transform))).method());
  }

  // === Constrained 路径测试 ===

  @Test
  void constrainedReliableSeedProducesConstrainedFrame() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var scene = findScene(field, camera, 0.11, 2.5);
    assertNotNull(scene, "Must find a projectable tag scene for Constrained test");
    var adapter =
        new PhotonFrameAdapter(
            camera,
            field,
            t -> Optional.of(new Rotation2d(scene.yaw())),
            () -> Optional.of(CALIBRATION));
    var frame = adapter.toFrame(result(1.0, scene.target()));
    assertEquals("CONSTRAINED", frame.method());
    assertFalse(frame.measurement().solution().independentHeading());
    assertEquals(0.11, frame.measurement().solution().ambiguity(), 1e-9);
    // rejection() 返回空串：通过有限值/时间/tagCount/场地/高度全部筛选。
    assertEquals(Status.SOLVED, frame.measurement().solution().status());
  }

  @Test
  void constrainedHighAmbiguitySeedPassesWeakSingleTagGate() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var scene = findScene(field, camera, 0.9, 2.5);
    assertNotNull(scene, "Must find a projectable tag scene for high-ambiguity Constrained");
    var adapter =
        new PhotonFrameAdapter(
            camera,
            field,
            t -> Optional.of(new Rotation2d(scene.yaw())),
            () -> Optional.of(CALIBRATION));
    var frame = adapter.toFrame(result(1.0, scene.target()));
    assertEquals("CONSTRAINED", frame.method());
    assertFalse(frame.measurement().solution().independentHeading());
    assertEquals(0.9, frame.measurement().solution().ambiguity(), 1e-9);
    // 高歧义 seed 成功的 CONSTRAINED 帧不被 WeakSingleTag 拒绝；rejection() 必须返回空串。
    assertEquals(Status.SOLVED, frame.measurement().solution().status());
  }

  @Test
  void constrainedEmptyWithReliableSeedFallsBackToSingleTagPnp() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    // 超过 10 个合法已知 Tag 使 native 返回 empty；seed 歧义 0.1 ≤ 阈值 → 回退 SINGLE_TAG_PNP。
    var tagIds = new TreeSet<>(FieldGeometry.tagIds(field));
    assertTrue(tagIds.size() >= 11, "Field needs >=11 tags for >10 native empty test");
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());
    var targets = new ArrayList<PhotonTrackedTarget>();
    int firstId = tagIds.first();
    targets.add(target(firstId, 0.1, trf));
    int count = 0;
    for (int other : tagIds) {
      if (other == firstId) {
        continue;
      }
      if (count >= 10) {
        break;
      }
      targets.add(target(other, 0.5, trf));
      count++;
    }
    var adapter =
        new PhotonFrameAdapter(
            camera, field, t -> Optional.of(new Rotation2d(0)), () -> Optional.of(CALIBRATION));
    var frame = adapter.toFrame(result(1.0, targets.toArray(new PhotonTrackedTarget[0])));
    assertEquals("SINGLE_TAG_PNP", frame.method());
    assertTrue(frame.measurement().solution().independentHeading());
    assertEquals(0.1, frame.measurement().solution().ambiguity(), 1e-9);
  }

  @Test
  void constrainedEmptyWithHighAmbiguitySeedDoesNotProduceSingleTagPnp() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    // 超过 10 个合法已知 Tag 使 native 返回 empty；seed 歧义 0.9 > 阈值 → 不产生 SINGLE_TAG_PNP。
    var tagIds = new TreeSet<>(FieldGeometry.tagIds(field));
    assertTrue(tagIds.size() >= 11, "Field needs >=11 tags for >10 native empty test");
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());
    var targets = new ArrayList<PhotonTrackedTarget>();
    int firstId = tagIds.first();
    targets.add(target(firstId, 0.9, trf));
    int count = 0;
    for (int other : tagIds) {
      if (other == firstId) {
        continue;
      }
      if (count >= 10) {
        break;
      }
      targets.add(target(other, 0.95, trf));
      count++;
    }
    var adapter =
        new PhotonFrameAdapter(
            camera, field, t -> Optional.of(new Rotation2d(0)), () -> Optional.of(CALIBRATION));
    var frame = adapter.toFrame(result(1.0, targets.toArray(new PhotonTrackedTarget[0])));
    // 高歧义 seed empty 不当合格观测，回退航向辅助或无解。
    assertNotEquals("SINGLE_TAG_PNP", frame.method());
    assertNotEquals("CONSTRAINED", frame.method());
  }

  @Test
  void missingCameraMatrixSkipsConstrained() throws Exception {
    // 真实 IO 边界：隔离 NetworkTableInstance + 真实 PhotonCamera，只发布 cameraDistortion（8 项），
    // cameraIntrinsics 不发布 → getCameraMatrix empty、getDistCoeffs present → Solver 跳过 Constrained，
    // 经真实 VisionIOPhotonVision.updateInputs 得到可靠 SINGLE_TAG_PNP 回退。
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var scene = findScene(field, camera, 0.11, 2.5);
    assertNotNull(scene, "Must find a projectable tag scene for missing-matrix test");
    try (var nt = NetworkTableInstance.create()) {
      var queue = new CameraQueue(nt, "missing-matrix");
      queue.unread = List.of(result(1.0, scene.target()));
      // 只发布 distortion；intrinsics 不发布。
      var table = queue.getCameraTable();
      var distPub = table.getDoubleArrayTopic("cameraDistortion").publish();
      distPub.set(DIST.getData(), 0);
      // 确认单边缺失：distCoeffs 发布成功、cameraMatrix 仍 empty。
      assertTrue(
          queue.getCameraMatrix().isEmpty(),
          "cameraMatrix must be empty when only distortion published");
      assertTrue(
          queue.getDistCoeffs().isPresent(),
          "distCoeffs must be present after publishing distortion");
      try (var reader =
          new VisionIOPhotonVision(queue, camera, field, t -> Optional.of(new Rotation2d(.1)))) {
        var inputs = new VisionIO.VisionIOInputs();
        reader.updateInputs(inputs);
        assertEquals(1, inputs.measurements.length);
        assertEquals(
            "SINGLE_TAG_PNP",
            inputs.methods[0],
            "Missing cameraMatrix must skip Constrained and fall back to reliable single-tag PnP");
        assertTrue(inputs.measurements[0].solution().independentHeading());
        distPub.close();
      }
    }
  }

  @Test
  void missingDistCoeffsSkipsConstrained() throws Exception {
    // 真实 IO 边界：只发布 cameraIntrinsics（9 项），cameraDistortion 不发布 → getDistCoeffs empty、
    // getCameraMatrix present → Solver 跳过 Constrained，可靠 SINGLE_TAG_PNP 回退。
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var scene = findScene(field, camera, 0.11, 2.5);
    assertNotNull(scene, "Must find a projectable tag scene for missing-dist test");
    try (var nt = NetworkTableInstance.create()) {
      var queue = new CameraQueue(nt, "missing-dist");
      queue.unread = List.of(result(1.0, scene.target()));
      var table = queue.getCameraTable();
      var intrinsicsPub = table.getDoubleArrayTopic("cameraIntrinsics").publish();
      intrinsicsPub.set(CAMERA_MAT.getData(), 0);
      // 确认单边缺失：cameraMatrix 发布成功、distCoeffs 仍 empty。
      assertTrue(
          queue.getCameraMatrix().isPresent(),
          "cameraMatrix must be present after publishing intrinsics");
      assertTrue(
          queue.getDistCoeffs().isEmpty(),
          "distCoeffs must be empty when only intrinsics published");
      try (var reader =
          new VisionIOPhotonVision(queue, camera, field, t -> Optional.of(new Rotation2d(.1)))) {
        var inputs = new VisionIO.VisionIOInputs();
        reader.updateInputs(inputs);
        assertEquals(1, inputs.measurements.length);
        assertEquals(
            "SINGLE_TAG_PNP",
            inputs.methods[0],
            "Missing cameraDistortion must skip Constrained and fall back to reliable single-tag PnP");
        assertTrue(inputs.measurements[0].solution().independentHeading());
        intrinsicsPub.close();
      }
    }
  }

  @Test
  void missingExposureHeadingSkipsConstrained() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());
    // 缺曝光航向 → 跳过 Constrained；可靠 seed 仍走 SINGLE_TAG_PNP。
    var adapter =
        new PhotonFrameAdapter(
            camera, field, t -> Optional.empty(), () -> Optional.of(CALIBRATION));
    var frame = adapter.toFrame(result(1.0, target(1, .05, trf)));
    assertEquals("SINGLE_TAG_PNP", frame.method());
  }

  @Test
  void unknownTagIdsProduceNoSolution() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());
    // 未知 ID 不在 fieldTagIds，不调用 Constrained，最终无解。
    var adapter =
        new PhotonFrameAdapter(
            camera, field, t -> Optional.of(new Rotation2d(0)), () -> Optional.of(CALIBRATION));
    var frame = adapter.toFrame(result(1.0, target(9999, .1, trf)));
    assertEquals("NO_SOLUTION", frame.method());
    assertEquals(0, frame.measurement().solution().tagCount());
  }

  @Test
  void invalidAmbiguityHasNoSeedForConstrained() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());
    // 歧义 -1 不回填为 0，不进入 seed 候选；无 seed → 跳过 Constrained。
    var adapter =
        new PhotonFrameAdapter(
            camera, field, t -> Optional.of(new Rotation2d(0)), () -> Optional.of(CALIBRATION));
    var frame = adapter.toFrame(result(1.0, target(1, -1, trf)));
    // 无 seed 跳过 Constrained；可靠 PnP 也排除 -1；有航向 → 航向辅助。
    assertEquals("HEADING_ASSISTED_SINGLE_TAG", frame.method());
  }

  @Test
  void twoKnownTagsProjectedFromSamePoseProduceConstrainedTagCount2() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    // 遍历所有标签对找到双标签均可投影的真实位姿（不构造任意角点）。
    var scene = findTwoTagScene(field, camera, 0.1);
    assertNotNull(scene, "Must find a pose projecting two adjacent tags into the image");
    var adapter =
        new PhotonFrameAdapter(
            camera,
            field,
            t -> Optional.of(new Rotation2d(scene.yaw())),
            () -> Optional.of(CALIBRATION));
    var frame = adapter.toFrame(result(1.0, scene.target1, scene.target2));
    // 双已知标签参与 Constrained：必须返回 CONSTRAINED 且 tagCount=2（非 SINGLE_TAG_PNP）。
    assertEquals("CONSTRAINED", frame.method());
    assertEquals(2, frame.measurement().solution().tagCount());
    assertFalse(frame.measurement().solution().independentHeading());
    assertEquals(Status.SOLVED, frame.measurement().solution().status());
  }

  @Test
  void nanAndInfinityAmbiguityDoNotBecomeSeed() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var tagIds = new TreeSet<>(FieldGeometry.tagIds(field));
    var id1 = tagIds.first();
    var id2 = tagIds.higher(id1);
    var id3 = tagIds.higher(id2);
    assertNotNull(id3, "Field needs >=3 tags for NaN/Infinity seed test");
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());
    // NaN 歧义目标在前、Infinity 歧义目标居中、正常已知 Tag 在后；三者均有 4 有限角点。
    // NaN 比较均 false，若不 finite 判断会被选为 seed 且阻止后续合法候选替换。
    var adapter =
        new PhotonFrameAdapter(
            camera, field, t -> Optional.of(new Rotation2d(0)), () -> Optional.of(CALIBRATION));
    var frame =
        adapter.toFrame(
            result(
                1.0,
                target(id1, Double.NaN, trf),
                target(id2, Double.POSITIVE_INFINITY, trf),
                target(id3, 0.1, trf)));
    // NaN/Infinity 不进入 seed；正常 Tag（0.1）被选。Constrained 成功或 empty 回退，ambiguity 均为 0.1。
    assertEquals(0.1, frame.measurement().solution().ambiguity(), 1e-9);
    assertNotEquals(Double.NaN, frame.measurement().solution().ambiguity());
  }

  @Test
  void constrainedYawBoundaryNearPlusMinusPiIsContinuous() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var scene = findSceneNearPi(field, camera, 0.11, 2.5);
    assertNotNull(scene, "Must find a tag scene with robot yaw near +/-pi for boundary test");
    double eps = 0.01;
    var adapterPos =
        new PhotonFrameAdapter(
            camera,
            field,
            t -> Optional.of(new Rotation2d(Math.PI - eps)),
            () -> Optional.of(CALIBRATION));
    var adapterNeg =
        new PhotonFrameAdapter(
            camera,
            field,
            t -> Optional.of(new Rotation2d(-Math.PI + eps)),
            () -> Optional.of(CALIBRATION));
    var framePos = adapterPos.toFrame(result(1.0, scene.target()));
    var frameNeg = adapterNeg.toFrame(result(1.0, scene.target()));
    // 两侧必须返回 CONSTRAINED（native empty 不能跳过本项）。
    assertEquals("CONSTRAINED", framePos.method(), "Positive side must be CONSTRAINED");
    assertEquals("CONSTRAINED", frameNeg.method(), "Negative side must be CONSTRAINED");
    // 两侧 finite。
    assertTrue(
        Double.isFinite(framePos.measurement().solution().x()), "Positive side x must be finite");
    assertTrue(
        Double.isFinite(framePos.measurement().solution().y()), "Positive side y must be finite");
    assertTrue(
        Double.isFinite(framePos.measurement().solution().yaw()),
        "Positive side yaw must be finite");
    assertTrue(
        Double.isFinite(frameNeg.measurement().solution().x()), "Negative side x must be finite");
    assertTrue(
        Double.isFinite(frameNeg.measurement().solution().y()), "Negative side y must be finite");
    assertTrue(
        Double.isFinite(frameNeg.measurement().solution().yaw()),
        "Negative side yaw must be finite");
    // wrap 后 yaw 误差连续：两侧 yaw 经 angleModulus 后差值应很小。
    double yawPos = Math.IEEEremainder(framePos.measurement().solution().yaw(), 2 * Math.PI);
    double yawNeg = Math.IEEEremainder(frameNeg.measurement().solution().yaw(), 2 * Math.PI);
    double yawDiff = Math.abs(Math.IEEEremainder(yawPos - yawNeg, 2 * Math.PI));
    double xyDiff =
        Math.hypot(
            framePos.measurement().solution().x() - frameNeg.measurement().solution().x(),
            framePos.measurement().solution().y() - frameNeg.measurement().solution().y());
    assertTrue(yawDiff < 0.1, "yaw should be continuous across +/-pi, got diff=" + yawDiff);
    // 平移连续而非相同：native 在 ±π 附近对 heading 输入有有限灵敏度，0.1 m 仍能捕捉跳跃式不连续。
    assertTrue(xyDiff < 0.1, "translation should be continuous, got diff=" + xyDiff);
  }

  // === 角点与重复 ID 边界 ===

  @Test
  void badOrNonFiniteCornersSkipConstrained() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    // 非有限角点：PhotonTrackedTarget 不校验 finiteness，可构造含 NaN 角点的目标；
    // Solver 的角点 finite 检查使整帧跳过 Constrained，回退可靠单标签 PnP（已有完整 PnP 变换）。
    var nanCorners =
        List.of(
            new TargetCorner(0, 0),
            new TargetCorner(Double.NaN, 0),
            new TargetCorner(1, 1),
            new TargetCorner(0, 1));
    var nanTarget =
        new PhotonTrackedTarget(
            0,
            0,
            1,
            0,
            1,
            -1,
            -1f,
            new Transform3d(new Translation3d(2, 0, 0), new Rotation3d()),
            new Transform3d(new Translation3d(2, 0, 0), new Rotation3d()),
            0.1,
            nanCorners,
            nanCorners);
    var adapter =
        new PhotonFrameAdapter(
            camera, field, t -> Optional.of(new Rotation2d(0)), () -> Optional.of(CALIBRATION));
    var frame = adapter.toFrame(result(1.0, nanTarget));
    // 非有限角点 → 跳过 Constrained；target 有完整 PnP 变换 → 回退 SINGLE_TAG_PNP。
    assertEquals(
        "SINGLE_TAG_PNP",
        frame.method(),
        "Non-finite corners must skip Constrained and fall back to single-tag PnP");
    assertTrue(frame.measurement().solution().independentHeading());
  }

  @Test
  void badCornerCountSkipsConstrained() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    // PhotonTrackedTarget 构造器仅 assert minAreaRectCorners.size()==4；detectedCorners 任意数量（>8 才裁剪）。
    // 用合法 4 项 minAreaRect + 3 项 detectedCorners 构造：Solver 的角点数量检查（!=4）使整帧跳过 Constrained。
    var threeCorners =
        List.of(new TargetCorner(0, 0), new TargetCorner(1, 0), new TargetCorner(1, 1));
    var badTarget =
        new PhotonTrackedTarget(
            0,
            0,
            1,
            0,
            1,
            -1,
            -1f,
            new Transform3d(new Translation3d(2, 0, 0), new Rotation3d()),
            new Transform3d(new Translation3d(2, 0, 0), new Rotation3d()),
            0.1,
            CORNERS,
            threeCorners);
    var adapter =
        new PhotonFrameAdapter(
            camera, field, t -> Optional.of(new Rotation2d(0)), () -> Optional.of(CALIBRATION));
    var frame = adapter.toFrame(result(1.0, badTarget));
    // detectedCorners 数量 != 4 → 跳过 Constrained；target 有完整 PnP 变换 → 回退 SINGLE_TAG_PNP。
    assertEquals(
        "SINGLE_TAG_PNP",
        frame.method(),
        "Non-4 detectedCorners must skip Constrained and fall back to single-tag PnP");
    assertTrue(frame.measurement().solution().independentHeading());
  }

  @Test
  void duplicateTagIdsProduceNoTags() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    // 构造带 MultiTag 元数据的结果，targetsUsed=原 result.targets 含重复 ID；
    // countValidTags 检测到重复 → tagCount=0 → rejection NoTags 终态。
    var trf = new Transform3d(new Translation3d(2, 0, 0), new Rotation3d());
    var targets = List.of(target(1, .1, trf), target(1, .2, trf));
    var result = multiTagResult(field, camera, 1.0, MULTI_TAG_ROBOT_POSE, targets);
    var adapter =
        new PhotonFrameAdapter(camera, field, t -> Optional.of(new Rotation2d(0)), noCalibration());
    var frame = adapter.toFrame(result);
    // 重复 ID 经 countValidTags 返回 0；MultiTag 路径仍返回，但 tagCount=0 → rejection NoTags。
    assertEquals(
        0, frame.measurement().solution().tagCount(), "Duplicate IDs must produce tagCount=0");
    assertEquals(Status.NO_TAGS, frame.measurement().solution().status());
  }

  // === MultiTag 独立性与不调用 heading/calibration ===

  @Test
  void multiTagDoesNotReadHeadingOrCalibration() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var targets =
        projectTagsFromPose(field, camera, 0.1, MULTI_TAG_ROBOT_POSE, MULTI_TAG_YAW, 3, 4);
    var result = multiTagResult(field, camera, 1.0, MULTI_TAG_ROBOT_POSE, targets);
    // heading 与 calibration 回调均抛异常：MultiTag 成功时不应调用。
    var adapter =
        new PhotonFrameAdapter(
            camera,
            field,
            t -> {
              throw new AssertionError("MultiTag must not read heading");
            },
            () -> {
              throw new AssertionError("MultiTag must not read calibration");
            });
    var frame = adapter.toFrame(result);
    assertEquals("MULTITAG", frame.method());
    assertTrue(frame.measurement().solution().independentHeading());
    assertEquals(2, frame.measurement().solution().tagCount());
  }

  @Test
  void multiTagIndependentHeadingNotOverriddenByConstrained() {
    var field = loadField();
    Camera camera = VisionConfig.combatA().cameras().get(0);
    var targets =
        projectTagsFromPose(field, camera, 0.1, MULTI_TAG_ROBOT_POSE, MULTI_TAG_YAW, 3, 4);
    var result = multiTagResult(field, camera, 1.0, MULTI_TAG_ROBOT_POSE, targets);
    // 历史航向与视觉解不同：MultiTag 仍用独立视觉航向，不被 Constrained 覆盖。
    var adapter =
        new PhotonFrameAdapter(
            camera,
            field,
            t -> Optional.of(new Rotation2d(MULTI_TAG_YAW + 1.0)),
            () -> Optional.of(CALIBRATION));
    var frame1 = adapter.toFrame(result);
    assertEquals("MULTITAG", frame1.method());
    assertTrue(
        frame1.measurement().solution().independentHeading(),
        "MultiTag must keep independentHeading=true");
    assertEquals(2, frame1.measurement().solution().tagCount());
    assertEquals(MULTI_TAG_YAW, frame1.measurement().solution().yaw(), 1e-9);
    // 同 adapter 递增时间的第二帧：持续独立航向，不读入偏置历史航向。
    var result2 = multiTagResult(field, camera, 1.02, MULTI_TAG_ROBOT_POSE, targets);
    var frame2 = adapter.toFrame(result2);
    assertEquals("MULTITAG", frame2.method());
    assertTrue(
        frame2.measurement().solution().independentHeading(),
        "MultiTag must keep independentHeading=true on second frame");
    assertEquals(2, frame2.measurement().solution().tagCount());
    assertEquals(MULTI_TAG_YAW, frame2.measurement().solution().yaw(), 1e-9);
  }
}
