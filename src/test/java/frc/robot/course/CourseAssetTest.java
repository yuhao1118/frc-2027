// 由 ChoreoLib 读取本车部署资源，把原生事件送进实际跟随器。纸面门表不负责解析文件。
// 布局分别走 WPILib 文件入口和当前 PhotonVision 配置的 Jsonb 入口。
package frc.robot.course;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.field.CourseField;
import frc.robot.pathplanning.GatedTrajectoryFollower;
import frc.robot.pathplanning.GatedTrajectoryFollower.Kind;
import frc.robot.pathplanning.GatedTrajectoryFollower.Status;
import frc.robot.pathplanning.TrajectoryConstants;
import frc.robot.pathplanning.TrajectoryRepository;
import io.avaje.jsonb.Jsonb;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.frcsim.course.Course;
import org.frcsim.course.Footprint;
import org.frcsim.course.Frame;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.photonvision.PhotonPoseEstimator;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Transform3d;

class CourseAssetTest {
  @Test
  void sameTagsInRobotAndCoprocessor() throws Exception {
    var json = Path.of("simulation/courses/practice-v3/practice-v3.json");
    var pv = Jsonb.instance().type(Field.class).fromJson(Files.readString(json));
    var estimator = new PhotonPoseEstimator(pv, new Transform3d());
    for (var field :
        List.of(CourseField.create(), Field.loadFromFile(json), estimator.getFieldTags())) {
      assertEquals("practice-v3", field.getName());
      assertEquals(16.518, field.getFieldLength());
      assertEquals(8.043, field.getFieldWidth());
      assertEquals(14, field.getTags().size());
      for (var tag : Course.TAGS) {
        var pose = field.getTagPose(tag.id()).orElseThrow();
        assertEquals(tag.x(), pose.getX());
        assertEquals(tag.y(), pose.getY());
        assertEquals(tag.z(), pose.getZ());
        assertEquals(0, pose.getRotation().getX());
        assertEquals(0, pose.getRotation().getY());
        assertEquals(tag.yaw(), pose.getRotation().getZ(), 1e-8);
      }
    }
  }

  @ParameterizedTest
  @EnumSource(Course.class)
  void exportsUseActualFollowerAndHaveClearance(Course course) {
    var repo = new TrajectoryRepository();
    var standard = repo.load("practice-v3-6766-a-standard-" + course.id()).orElseThrow();
    var open = repo.load("practice-v3-6766-a-open-" + course.id()).orElseThrow();
    verify(standard, course);
    verify(open, course);
    assertTrue(open.getTotalTime() < standard.getTotalTime());
  }

  private void verify(Trajectory<SwerveSample> path, Course course) {
    var foot = new Footprint(course, .90, .90);
    double peak = 0, distance = 0;
    var previous = frame(path.samples().getFirst());
    for (var sample : path.samples()) {
      var p = frame(sample);
      foot.sweep(previous, p);
      peak = Math.max(peak, p.speed());
      distance += Math.hypot(p.x() - previous.x(), p.y() - previous.y());
      previous = p;
    }
    System.out.printf(
        "%s  n=%d  t=%.5f  d=%.4f  vmax=%.4f  cone=%.4f  side=%.4f%n",
        path.name(),
        path.samples().size(),
        path.getTotalTime(),
        distance,
        peak,
        foot.clearance(),
        foot.boundary());
    assertTrue(foot.clearance() >= .10);
    assertTrue(foot.boundary() >= .10);
    for (var end : List.of(path.samples().getFirst(), path.samples().getLast())) {
      var p = frame(end);
      assertEquals(0, p.distance(course.start()), 1e-4);
      assertEquals(0, p.yaw(), 1e-4);
      assertEquals(0, p.speed(), 1e-4);
      assertEquals(0, p.omega(), 1e-4);
    }
    int passes = 3;
    if (course == Course.SPRINT) passes = 1;
    var config = TrajectoryConstants.gateConfig();
    var gates = config.buildGates(path);
    assertEquals(passes, path.getEvents("pass").size());
    assertEquals(1, path.getEvents("settle").size());
    assertEquals(passes + 1, gates.size());
    assertEquals(Kind.SETTLE, gates.getLast().kind());
    assertEquals(path.getTotalTime(), gates.getLast().timeSeconds(), 1e-5);
    var mid = frame(path.sampleAt(gates.get(passes / 2).timeSeconds(), false).orElseThrow());
    if (course == Course.DOUBLE_EIGHT) {
      assertTrue(mid.speed() > .1);
      assertEquals(0, mid.distance(course.start()), 1e-3);
    } else {
      assertEquals(0, mid.speed(), 1e-3);
      if (course == Course.SPRINT) assertEquals(0, mid.distance(Course.Point.Q), 1e-3);
      else assertEquals(0, mid.distance(Course.Point.R), 1e-3);
    }
    var follower = new GatedTrajectoryFollower(path, config, TrajectoryConstants.followerTuning());
    var status = Status.RUNNING;
    for (double t = 0; t < path.getTotalTime() + .5; t += .01) {
      var sample = path.sampleAt(t, false).orElseThrow();
      status = follower.step(t, sample.getPose(), sample.getChassisSpeeds()).status();
    }
    assertEquals(Status.SUCCESS, status);
  }

  private static Frame frame(SwerveSample p) {
    return new Frame(p.t, p.x, p.y, p.heading, p.vx, p.vy, p.omega);
  }
}
