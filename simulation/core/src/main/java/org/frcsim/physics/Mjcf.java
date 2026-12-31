// 由车型和场地几何生成 MuJoCo 原生 MJCF。场地物体与车体共用三维碰撞。
// 轮地配对只解法向，切向由 BrushTire 提供。除轮地外全部保留原生接触。
package org.frcsim.physics;

import java.util.ArrayList;
import java.util.List;
import org.frcsim.physics.MujocoWorld.Point;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.swerve.ChassisSpec;

final class Mjcf {
  private final StringBuilder assets = new StringBuilder();
  private final StringBuilder bodies = new StringBuilder();
  private final StringBuilder motors = new StringBuilder();
  private final StringBuilder pairs = new StringBuilder();
  private final List<String> surfaces = new ArrayList<>();

  Mjcf() {
    bodies.append("<geom name='floor' group='1' type='plane' size='0 0 1'/>");
    surfaces.add("floor");
  }

  void box(String id, Pose pose, double length, double width, double bottom, double height) {
    bodies.append(
        "<geom name='%s' type='box' pos='%s %s %s' euler='0 0 %s' size='%s %s %s'/>"
            .formatted(
                id,
                pose.x(),
                pose.y(),
                bottom + height / 2,
                pose.yaw(),
                length / 2,
                width / 2,
                height / 2));
  }

  void disk(String id, Point point, double radius, double height) {
    bodies.append(
        "<geom name='%s' type='cylinder' pos='%s %s %s' size='%s %s'/>"
            .formatted(id, point.x(), point.y(), height / 2, radius, height / 2));
  }

  void polygon(String id, List<Point> points, double height) {
    var vertices = new StringBuilder();

    for (var p : points) {
      vertex(vertices, p.x(), p.y(), 0);
      vertex(vertices, p.x(), p.y(), height);
    }

    mesh(id, vertices, new Pose(0, 0, 0), 0);
  }

  void ramp(String id, Ramp ramp) {
    var vertices = new StringBuilder();

    for (int end : new int[] {-1, 1}) {
      for (int side : new int[] {-1, 1}) {
        double x = end * ramp.length() / 2;
        double y = side * ramp.width() / 2;

        vertex(vertices, x, y, 0);

        if (ramp.lip() > 0) {
          vertex(vertices, x, y, ramp.lip());
        }

        if (end == 1 || ramp.halfCrest() > 0) {
          vertex(vertices, end * ramp.halfCrest(), y, ramp.height());
        }
      }
    }

    mesh(id, vertices, ramp.pose(), 1);
    surfaces.add(id);
  }

  private static void vertex(StringBuilder list, double x, double y, double z) {
    list.append(x).append(' ').append(y).append(' ').append(z).append(' ');
  }

  private void mesh(String id, StringBuilder vertices, Pose pose, int group) {
    assets.append("<mesh name='%s' vertex='%s'/>".formatted(id, vertices));
    bodies.append(
        "<geom name='%s' type='mesh' mesh='%s' group='%s' pos='%s %s 0' euler='0 0 %s'/>"
            .formatted(id, id, group, pose.x(), pose.y(), pose.yaw()));
  }

  // 每个子件按 150 g、各向等惯量估计。把它们从整车质量、静矩和惯量中扣除。
  private static final double CHILD_MASS = .15;
  private static final double CHILD_INERTIA = .00015;

  private static String inertia(ChassisSpec spec) {
    var base = spec.underbody();
    double mass = spec.massKg() - 8 * CHILD_MASS;
    double z = (spec.massKg() * base.centerHeight() - 8 * CHILD_MASS * base.axleHeight()) / mass;
    double dz = z - base.centerHeight();
    double axleOffset = base.axleHeight() - base.centerHeight();
    double vertical = mass * dz * dz + 8 * CHILD_MASS * axleOffset * axleOffset;
    double roll = base.rollInertia() - vertical;
    double pitch = base.pitchInertia() - vertical;
    double yaw = spec.inertia();

    for (var p : spec.wheels()) {
      double x = CHILD_MASS * p.x() * p.x();
      double y = CHILD_MASS * p.y() * p.y();
      roll -= 2 * (y + CHILD_INERTIA);
      pitch -= 2 * (x + CHILD_INERTIA);
      yaw -= 2 * (x + y + CHILD_INERTIA);
    }

    if (mass <= 0
        || spec.wheelDynamics().inertia() <= CHILD_INERTIA
        || spec.steering().inertia() <= 2 * CHILD_INERTIA) {
      throw new IllegalArgumentException("子件超过整车质量或轴端惯量预算");
    }

    return "<inertial pos='0 0 %s' mass='%s' diaginertia='%s %s %s'/>"
        .formatted(dz, mass, roll, pitch, yaw);
  }

  void car(int index, ChassisSpec spec, Pose start, double lift, double pitch, double roll) {
    String id = "v" + index;

    // 自由关节放在整车质心，使整车在无支撑时的平动不受轮轴反扭矩影响。
    double cg = spec.underbody().centerHeight();
    double z = spec.wheelDynamics().radius() - spec.underbody().axleHeight() + lift;
    int bit = 1 << (index + 1);
    String collision = "contype='%s' conaffinity='%s'".formatted(bit, Integer.MAX_VALUE ^ bit);

    bodies.append(
        "<body name='%s' pos='%s %s %s' euler='%s %s %s'><freejoint/>"
            .formatted(id, start.x(), start.y(), z + cg, roll, pitch, start.yaw()));
    bodies.append("<site name='%s' pos='0 0 %s'/>".formatted(id, -cg));
    bodies.append(inertia(spec));
    int n = 0;

    for (var p : spec.contactParts()) {
      String material = "priority='1' friction='%s'".formatted(spec.underbody().friction());

      if (spec.underbody().friction() == 0) {
        material = "priority='1' condim='1'";
      }

      // 梁、角板接触采用直接刚度与阻尼。坡脊擦到角板时，接触持续时间会影响竖直冲量。
      material += " solref='-40000 -800'";

      if (n == spec.underbody().parts().size()) {
        material = "solref='-5000 -800' friction='%s'".formatted(spec.bumperFriction());
      }

      bodies.append(
          """
        <geom name='%s_p%s' %s group='3' type='box' size='%s %s %s' pos='%s %s %s' %s/>
        """
              .formatted(
                  id,
                  n++,
                  collision,
                  p.length() / 2,
                  p.width() / 2,
                  p.thickness() / 2,
                  p.x(),
                  p.y(),
                  p.bottom() + p.thickness() / 2 - cg,
                  material));
    }

    for (int i = 0; i < 4; i++) {
      module(spec, id, i, collision);
    }

    bodies.append("</body>");
  }

  private void module(ChassisSpec spec, String id, int i, String collision) {
    var p = spec.wheels().get(i);
    String wheel = id + "_w" + i;
    String steer = id + "_s" + i;
    String child =
        "<inertial mass='%s' pos='0 0 0' diaginertia='%s %s %s'/>"
            .formatted(CHILD_MASS, CHILD_INERTIA, CHILD_INERTIA, CHILD_INERTIA);

    bodies.append(
        """
        <body pos='%s %s %s'>%s
          <joint name='%s' axis='0 0 1' solreffriction='.002 1' solimpfriction='.995 .995 .001' armature='%s' frictionloss='%s'/>
          <body>%s
            <joint name='%s' axis='0 1 0' armature='%s' frictionloss='%s'/>
            <geom name='%s' group='2' %s type='sphere' size='%s'/>
          </body>
        </body>
        """
            .formatted(
                p.x(),
                p.y(),
                spec.underbody().axleHeight() - spec.underbody().centerHeight(),
                child,
                steer,
                spec.steering().inertia() - 2 * CHILD_INERTIA,
                spec.steering().dragNm(),
                child,
                wheel,
                spec.wheelDynamics().inertia() - CHILD_INERTIA,
                spec.wheelDynamics().bearingDragNm(),
                wheel,
                collision,
                spec.wheelDynamics().radius()));

    for (String axis : List.of(wheel, steer)) {
      motors.append("<motor name='%s' joint='%s' gear='1'/>".formatted(axis, axis));
    }

    for (String s : surfaces) {
      pairs.append("<pair geom1='%s' geom2='%s' condim='1'/>".formatted(wheel, s));
    }
  }

  // 法向刚度和阻尼用 MuJoCo 的直接格式。平地和直坡共用一套轮胎接触参数。
  String xml(double dt) {
    return """
        <mujoco>
          <compiler angle='radian' eulerseq='XYZ'/>
          <option timestep='%s' gravity='0 0 -9.81' integrator='Euler' cone='elliptic' tolerance='1e-12'/>
          <default>
            <geom solref='.002 1' solimp='.98 .99 .001' friction='.45' conaffinity='0'/>
            <pair solref='-48000 -800' solimp='.98 .99 .001'/>
          </default>
          <asset>%s</asset>
          <worldbody>%s</worldbody>
          <contact>%s</contact>
          <actuator>%s</actuator>
        </mujoco>
        """
        .formatted(dt, assets, bodies, pairs, motors);
  }
}
