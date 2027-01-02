// 用整车日志独立核对曝光、实际绕行和两辆车的真值净距。
// 碰撞对照沿用同一物理世界，必须没有检测帧和动态占用。
package frc.robot.course;

import static org.junit.jupiter.api.Assertions.*;

import combata.installation.ChassisAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.vision.VisionIOInputsAutoLogged;
import frc.robot.support.SimLog.Frame;
import java.awt.geom.Line2D;
import java.awt.geom.Rectangle2D;
import java.util.Arrays;
import java.util.DoubleSummaryStatistics;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;

final class VehicleAvoidanceChecks {
  private static final String SIM = "RealOutputs/Simulation/";
  private static final String OPTICS = SIM + "Optics/robot-front/";
  private static final String PHYSICS = SIM + "Physics/";
  private static final String STATE = "RealOutputs/RobotState/Obstacles/";
  private static final String PATH = "RealOutputs/Pathfinding/";

  private VehicleAvoidanceChecks() {}

  static void verify(List<Frame> frames, boolean avoid) {
    var first = frames.getFirst();
    // 两车同型。按场景装配的物理尺寸独立检查车端标称值与余量。
    var bumper = ChassisAssembly.nominal(DriveConfig.combatA()).bumper();
    double radii = Math.hypot(bumper.length(), bumper.width());
    double heightDelta = bumper.bottom() + bumper.thickness() / 2 - .50;
    var history = TimeInterpolatableBuffer.<Translation2d>createBuffer(.5);
    var speeds = TimeInterpolatableBuffer.createDoubleBuffer(.5);
    Map<Long, Double> shots = new HashMap<>();
    var errors = new DoubleSummaryStatistics();
    var ranges = new DoubleSummaryStatistics();
    double maxDelay = 0, maxAge = 0, maxSpeed = 0, minGap = Double.POSITIVE_INFINITY;
    Translation2d lastRelative = null;
    var start = first.pose("Simulation/GroundTruth").getTranslation();
    var previous = start;
    Rectangle2D firstBox = null;
    double previousTime = Double.NaN;
    double exposureSpeed = 0;
    boolean started = false;
    for (var f : frames) {
      assertEquals(first.number(PHYSICS + "DroppedSeconds"), f.number(PHYSICS + "DroppedSeconds"));
      assertEquals(first.integer(PHYSICS + "Overflow"), f.integer(PHYSICS + "Overflow"));
      assertTrue(f.flag(PHYSICS + "RunValid") && f.flag(SIM + "Battery/RunValid"));
      var car = f.data().get(SIM + "ImpactCar/Pose", Pose2d.struct, new Pose2d[0]);
      assertEquals(1, car.length);
      var raw = new VisionIOInputsAutoLogged();
      raw.fromLog(f.data().getSubtable("Vision/Frames"));
      var centers = points(f, STATE + "Centers");
      var corners = points(f, PATH + "DynamicObstacles");
      if (!avoid) {
        assertEquals(0, raw.objectDetections.length);
        assertEquals(0, centers.length);
        assertEquals(0, corners.length);
        continue;
      }

      var other = car[0].getTranslation();
      history.addSample(f.number(PHYSICS + "DeviceTime"), other);
      speeds.addSample(f.number(PHYSICS + "DeviceTime"), f.number(SIM + "ImpactCar/Speed"));
      maxSpeed = Math.max(maxSpeed, f.number(SIM + "ImpactCar/Speed"));
      var position = f.pose("Simulation/GroundTruth").getTranslation();
      if (firstBox != null) {
        assertFalse(
            firstBox.intersectsLine(
                previous.getX(), previous.getY(), position.getX(), position.getY()),
            "车心穿过首次占用");
      }
      previous = position;
      var relative = position.minus(other);
      if (lastRelative != null) {
        minGap =
            Math.min(
                minGap,
                Line2D.ptSegDist(
                        lastRelative.getX(),
                        lastRelative.getY(),
                        relative.getX(),
                        relative.getY(),
                        0,
                        0)
                    - radii);
      }
      lastRelative = relative;

      shots.put(f.integer(OPTICS + "Sequence"), f.number(OPTICS + "ProjectedAt"));
      if (centers.length == 0) {
        assertEquals(0, corners.length);
        started |= f.modelSpeed() > .05;
        continue;
      }
      assertTrue(started, "有效检测必须在发车后出现");
      assertEquals(1, centers.length);
      double capture = f.number(STATE + "CaptureTime");
      maxAge = Math.max(maxAge, f.time() - capture);
      if (capture != previousTime) {
        var detection =
            Arrays.stream(raw.objectDetections)
                .filter(t -> t.captureTime() == capture && t.classId() == 0)
                .findFirst()
                .orElseThrow();
        assertEquals("robot-front", raw.cameras[detection.cameraIndex()]);
        assertTrue(detection.confidence() >= .5 && detection.pitchDeg() < 0);
        double projected = shots.get(detection.sequence());
        assertTrue(
            projected >= history.getInternalBuffer().firstKey()
                && projected <= history.getInternalBuffer().lastKey());
        errors.accept(centers[0].getDistance(history.getSample(projected).orElseThrow()));
        exposureSpeed = speeds.getSample(projected).orElseThrow();
        ranges.accept(heightDelta / Math.tan(Math.toRadians(detection.pitchDeg())));
        maxDelay = Math.max(maxDelay, Math.abs(capture - projected));
        previousTime = capture;
      }
      assertEquals(2, corners.length);
      var bounds =
          new Rectangle2D.Double(
              corners[0].getX(),
              corners[0].getY(),
              corners[1].getX() - corners[0].getX(),
              corners[1].getY() - corners[0].getY());
      double margin = radii + .05;
      assertTrue(
          bounds.contains(other.getX() - margin, other.getY() - margin, 2 * margin, 2 * margin),
          () -> "占用未覆盖车体与净空 " + f.time() + " " + bounds + " " + other);

      if (firstBox == null) {
        // 按发车至首次观测的实测方向延伸，检查这辆车确实挡在前路。
        var forward = position.minus(start);
        var end = position.plus(forward.times(position.getDistance(other) / forward.getNorm()));
        assertTrue(bounds.intersectsLine(position.getX(), position.getY(), end.getX(), end.getY()));
        assertTrue(exposureSpeed > .1, "首帧对手未移动");
        firstBox = bounds;
      }
    }

    if (avoid) {
      assertNotNull(firstBox, "未发现移动车辆");
      System.out.printf(
          "观测 %d 帧，量程 %.3f–%.3f m，中心误差均值/最大 %.3f/%.3f m，曝光时差最大 %.4f s，帧龄最大 %.4f s，车间净距 %.3f m，对方峰速 %.3f m/s%n",
          errors.getCount(),
          ranges.getMin(),
          ranges.getMax(),
          errors.getAverage(),
          errors.getMax(),
          maxDelay,
          maxAge,
          minGap,
          maxSpeed);
      assertTrue(errors.getMax() <= .30, "车辆投影误差超出预算");
      assertTrue(minGap >= .05, "车间净空不足");
      assertTrue(maxSpeed <= 1, "超出训练速度预算");
      assertTrue(maxAge <= .15, "过期占用未撤销");
      assertEquals(0, points(frames.getLast(), PATH + "DynamicObstacles").length);
    }
  }

  private static Translation2d[] points(Frame frame, String key) {
    assertNotNull(frame.data().get(key), key);
    return frame.data().get(key, Translation2d.struct, new Translation2d[0]);
  }
}
