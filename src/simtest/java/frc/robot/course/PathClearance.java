// 用本次物理世界的边线、多边形和圆柱独立测量净距。路径和真值各检查一次。
// 检查相邻位置之间的完整线段，扣除保险杠外接半径。这里没有机器人寻路地图依赖。
package frc.robot.course;

import static org.junit.jupiter.api.Assertions.*;

import combata.installation.ChassisAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.SimLog;
import frc.robot.support.SimLog.Frame;
import java.awt.geom.Line2D;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import practice.Obstacles;

public final class PathClearance {
  private static final String ARENA = "RealOutputs/Simulation/Arena/";

  private record Shape(String name, Translation2d[] outline, double radius) {
    double distance(Line2D.Double motion) {
      if (radius > 0) {
        var center = outline[0];
        return motion.ptSegDist(center.getX(), center.getY()) - radius;
      }

      // 两线段若不相交，最近点对至少有一个点是某条线段的端点。
      double best = Double.POSITIVE_INFINITY;

      for (int i = 1; i < outline.length; i++) {
        var edge = line(outline[i - 1], outline[i]);

        if (edge.intersectsLine(motion)) {
          return 0;
        }

        best = Math.min(best, edge.ptSegDist(motion.x1, motion.y1));
        best = Math.min(best, edge.ptSegDist(motion.x2, motion.y2));
        best = Math.min(best, motion.ptSegDist(edge.x1, edge.y1));
        best = Math.min(best, motion.ptSegDist(edge.x2, edge.y2));
      }

      return best;
    }
  }

  private final List<Shape> shapes = new ArrayList<>();
  private final double bumper;
  private final Shape obstacle;
  private final double[] sections;
  private int crossed;
  private double minimum = Double.POSITIVE_INFINITY;
  private String nearest;
  private double time;

  PathClearance(Frame frame) {
    var body = ChassisAssembly.nominal(DriveConfig.combatA()).bumper();
    bumper = Math.hypot(body.length(), body.width()) / 2;
    var world = frame.output("Simulation/Run/World");
    boolean practice = world.equals("practice");
    boolean local =
        frame.output("Auto/Name").equals("practice-three-post")
            || frame.output("Simulation/Run/Exercise").equals("RESTART");
    boolean shortCourse = frame.data().get("Field/Course", "").equals("pathfind-short");

    if (shortCourse) {
      sections = new double[] {8.25};
    } else if (!practice || local) {
      sections = new double[0];
    } else if (frame.pose("Pathfinding/StartPose").getX() < 8.25) {
      sections = new double[] {8.25, 11.50, 13.50};
    } else {
      sections = new double[] {11.50, 13.50};
    }

    var boundary = outline(frame, "Boundary");
    assertEquals(5, boundary.length);
    shapes.add(new Shape("内墙", boundary, 0));

    int obstacleIndex =
        switch (world) {
          case "practice", "2026" -> 0;
          case "2024" -> 2;
          case "2025" -> 4;
          default -> throw new IllegalArgumentException(world);
        };

    String name =
        switch (world) {
          case "practice" -> "中央岛";
          case "2024" -> "Stage 西支脚";
          case "2025" -> "蓝 Reef";
          case "2026" -> "蓝 Hub";
          default -> throw new IllegalArgumentException(world);
        };

    for (int i = 0; i < 24; i++) {
      var points = outline(frame, "Solid" + i);

      if (points.length == 0) {
        break;
      }

      if (practice && i > 0) {
        // 圆柱图层只是显示折线，按物理半径精确计算。
        var post = Obstacles.POSTS.get(i - 1);
        var center = new Translation2d(post.x(), post.y());

        for (var point : points) {
          assertEquals(post.radius(), point.getDistance(center), 1e-7);
        }

        shapes.add(new Shape(post.name(), new Translation2d[] {center}, post.radius()));
      } else {
        String label = "Solid" + i;

        if (i == obstacleIndex) {
          label = name;
        }

        if (world.equals("2025") && i == 6) {
          label = "Barge";
        }

        assertEquals(points[0], points[points.length - 1]);
        shapes.add(new Shape(label, points, 0));
      }
    }

    int expected =
        switch (world) {
          case "practice" -> 4;
          case "2024", "2026" -> 10;
          case "2025" -> 7;
          default -> throw new IllegalArgumentException(world);
        };

    assertEquals(expected + 1, shapes.size(), "物理障碍图层缺失");

    if (practice) {
      var ramp = outline(frame, "Mark0");
      assertEquals(5, ramp.length);
      shapes.add(new Shape("坡面", ramp, 0));
    }

    obstacle = shapes.get(obstacleIndex + 1);

    // 用放线尺寸独立复核三桩。若直接取被测任务的避障参数，任务和检查可能一起漏掉同一根桩。
    if (local) {
      for (double x : new double[] {2, 4, 6}) {
        shapes.add(new Shape("软桩 " + x, new Translation2d[] {new Translation2d(x, 5)}, .12));
      }

      shapes.add(
          new Shape(
              "三桩边线",
              new Translation2d[] {
                new Translation2d(.25, 3),
                new Translation2d(7.75, 3),
                new Translation2d(7.75, 7),
                new Translation2d(.25, 7),
                new Translation2d(.25, 3)
              },
              0));
    }
  }

  private static Translation2d[] outline(Frame frame, String key) {
    assertNotNull(frame.data().get(ARENA + key), key);
    return frame.data().get(ARENA + key, Translation2d.struct, new Translation2d[0]);
  }

  private static Line2D.Double line(Translation2d a, Translation2d b) {
    return new Line2D.Double(a.getX(), a.getY(), b.getX(), b.getY());
  }

  void checkDetour(Pose2d start, Pose2d goal) {
    var direct = line(start.getTranslation(), goal.getTranslation());

    if (start.getX() > 9) {
      assertTrue(
          shapes.stream().anyMatch(shape -> shape.radius() > 0 && shape.distance(direct) < bumper));
    } else {
      assertEquals(0, obstacle.distance(direct), 1e-8, "直线未穿过 " + obstacle.name());
    }
  }

  void measure(Pose2d a, Pose2d b, double at) {
    while (crossed < sections.length
        && a.getX() < sections[crossed]
        && b.getX() >= sections[crossed]) {
      crossed++;
    }

    var motion = line(a.getTranslation(), b.getTranslation());

    for (var shape : shapes) {
      double space = shape.distance(motion) - bumper;
      assertTrue(Double.isFinite(space));

      if (space < minimum) {
        minimum = space;
        nearest = shape.name();
        time = at;
      }
    }

    if (a.getX() < 11.5 && b.getX() >= 11.5 && obstacle.name().equals("中央岛")) {
      double portion = (11.5 - a.getX()) / (b.getX() - a.getX());
      double y = a.getY() + portion * (b.getY() - a.getY());

      assertTrue(y < Obstacles.SOUTH.y() || y > Obstacles.NORTH.y(), "动态路线穿门");
    }
  }

  // 同一局的中断滑行与手动归位也在三桩区域内，查相邻两次启动的衔接。
  public static void verifyTravel(SimLog run, String label) {
    var clearance = new PathClearance(run.active().getLast());
    var previous = run.before().getLast().pose("Simulation/GroundTruth");
    var frames = new ArrayList<>(run.active());

    frames.addAll(run.after());

    for (var f : frames) {
      var pose = f.pose("Simulation/GroundTruth");
      assertNull(f.data().get("RealOutputs/Drive/PoseReset"));
      assertEquals(0, f.integer(ARENA + "ContactCount"));
      assertTrue(
          pose.getTranslation().getDistance(previous.getTranslation()) < .10, label + "出现跳变");
      clearance.measure(previous, pose, f.time());
      previous = pose;
    }

    clearance.verify(label);
  }

  void verify(String label) {
    System.out.printf("%s净距 %.4f m，对象 %s，样本 %.6f%n", label, minimum, nearest, time);
    assertEquals(sections.length, crossed, "未按顺序越过障碍截面");
    assertTrue(minimum >= .05, label + " 贴近 " + nearest + "，车体净距 " + minimum);
  }
}
