// 由 ChoreoLib 读取本车部署资源，把原生事件送进实际跟随器。纸面门表不负责解析文件。
// 布局分别走 WPILib 文件入口和当前 PhotonVision 配置的 Jsonb 入口。
package frc.robot.course;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.field.FieldAssembly;
import frc.robot.pathplanning.GatedTrajectoryFollower;
import frc.robot.pathplanning.GatedTrajectoryFollower.Kind;
import frc.robot.pathplanning.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.pathplanning.pathloader.ChoreoPathLoader;
import io.avaje.jsonb.Jsonb;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.photonvision.PhotonPoseEstimator;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Transform3d;
import practice.Practice;
import practice.PracticeStart;

class CourseAssetTest {
  @Test
  void sameTagsInRobotAndCoprocessor() throws Exception {
    var json = Path.of("simulation/fields/practice/practice-v3.json");
    var pv = Jsonb.instance().type(Field.class).fromJson(Files.readString(json));
    var estimator = new PhotonPoseEstimator(pv, new Transform3d());
    for (var field :
        List.of(
            FieldAssembly.practiceField(), Field.loadFromFile(json), estimator.getFieldTags())) {
      assertEquals("practice-v3", field.getName());
      assertEquals(16.518, field.getFieldLength());
      assertEquals(8.043, field.getFieldWidth());
      assertEquals(14, field.getTags().size());
      for (int id = 1; id <= 14; id++) {
        var tag = field.getTagPose(id).orElseThrow();
        assertEquals(pv.getTagPose(id).orElseThrow(), tag);
        assertEquals(0, tag.getRotation().getX(), 1e-8);
        assertEquals(0, tag.getRotation().getY(), 1e-8);
      }
      assertEquals(4, field.getTagPose(1).orElseThrow().getY());
      assertEquals(Practice.LENGTH, field.getTagPose(10).orElseThrow().getX());
      assertEquals(Practice.WIDTH, field.getTagPose(14).orElseThrow().getY());
    }
  }

  @ParameterizedTest
  @EnumSource(PracticeStart.class)
  void exportsUseActualFollowerAndHaveClearance(PracticeStart course) {
    var repo = new ChoreoPathLoader();
    var standard = repo.load("practice-v3-6766-a-standard-" + course.id()).orElseThrow();
    var open = repo.load("practice-v3-6766-a-open-" + course.id()).orElseThrow();
    verify(standard, course);
    verify(open, course);
    assertTrue(open.getTotalTime() < standard.getTotalTime());
  }

  private void verify(Trajectory<SwerveSample> path, PracticeStart course) {
    var bounds = Practice.CONE_ZONE;
    if (course == PracticeStart.SPRINT) bounds = Practice.STRAIGHT;
    double cone = Double.POSITIVE_INFINITY;
    double edge = Double.POSITIVE_INFINITY;
    // 每毫秒按实际车头方向检查保险杠外缘。与柱体净空、行程起末速度各自独立。
    for (double t = 0; t < path.getTotalTime(); t += .001) {
      var p = path.sampleAt(t, false).orElseThrow();
      double c = Math.cos(p.heading), s = Math.sin(p.heading);
      double half = .45 * (Math.abs(s) + Math.abs(c));
      edge =
          Math.min(
              edge,
              Math.min(
                      Math.min(p.x - bounds.west(), bounds.east() - p.x),
                      Math.min(p.y - bounds.south(), bounds.north() - p.y))
                  - half);
      for (var post : Practice.CONES) {
        double x = post.x() - p.x, y = post.y() - p.y;
        double dx = Math.max(0, Math.abs(c * x + s * y) - .45);
        double dy = Math.max(0, Math.abs(c * y - s * x) - .45);
        cone = Math.min(cone, Math.hypot(dx, dy) - Practice.CONE_RADIUS);
      }
    }
    System.out.printf(
        "%s t=%.3f s 桩距 %.4f m 边距 %.4f m%n", path.name(), path.getTotalTime(), cone, edge);
    assertTrue(cone >= .10);
    assertTrue(edge >= .10);
    for (var p : List.of(path.samples().getFirst(), path.samples().getLast())) {
      assertEquals(course.start().x(), p.x, 1e-4);
      assertEquals(course.start().y(), p.y, 1e-4);
      assertEquals(0, p.heading, 1e-4);
      assertEquals(0, Math.hypot(p.vx, p.vy), 1e-4);
      assertEquals(0, p.omega, 1e-4);
    }
    int passes = 3;
    if (course == PracticeStart.SPRINT) passes = 1;
    var config = TrajectoryConstants.gateConfig();
    var gates = config.buildGates(path);
    assertEquals(passes, path.getEvents("pass").size());
    assertEquals(1, path.getEvents("settle").size());
    assertEquals(passes + 1, gates.size());
    assertEquals(Kind.SETTLE, gates.getLast().kind());
    assertEquals(path.getTotalTime(), gates.getLast().timeSeconds(), 1e-5);
    var mid = path.sampleAt(gates.get(passes / 2).timeSeconds(), false).orElseThrow();
    double speed = Math.hypot(mid.vx, mid.vy);
    if (course == PracticeStart.DOUBLE_EIGHT) {
      assertTrue(speed > .1);
      assertEquals(4, mid.x, .001);
      assertEquals(4, mid.y, .001);
    } else {
      assertEquals(0, speed, .001);
      if (course == PracticeStart.SPRINT) {
        assertEquals(14.5, mid.x, .001);
        assertEquals(1, mid.y, .001);
      } else {
        assertEquals(7, mid.x, .001);
        assertEquals(5, mid.y, .001);
      }
    }
    var follower = new GatedTrajectoryFollower(path, config, TrajectoryConstants.followerTuning());
    var status = Status.RUNNING;
    for (double t = 0; t < path.getTotalTime() + .5; t += .01) {
      var sample = path.sampleAt(t, false).orElseThrow();
      status = follower.step(t, sample.getPose(), sample.getChassisSpeeds()).status();
    }
    assertEquals(Status.SUCCESS, status);
  }
}
