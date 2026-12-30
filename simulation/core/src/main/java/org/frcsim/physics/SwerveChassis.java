// 一辆车只接收八个轴端转矩。轮速、转向和整车姿态全部来自场内同一次求解。
// 触点与冲量反映刚刚走完的一步，位姿和间隙取步末。机身与整车质心分开记录。
package org.frcsim.physics;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.MujocoWorld.Velocity;
import org.frcsim.swerve.ChassisSpec;

public final class SwerveChassis {
  public record Input(double driveNm, double steerNm) {
    public Input {
      if (!Double.isFinite(driveNm) || !Double.isFinite(steerNm)) {
        throw new IllegalArgumentException("轮端转矩须为有限值");
      }
    }
  }

  public record WheelState(
      double radians,
      double radiansPerSecond,
      double azimuth,
      double steerRate,
      double longitudinalSlip,
      double lateralSlip,
      double predictedNewtons,
      double normalNewtons,
      double tractionImpulse,
      double gripLimit,
      double gap,
      double normalImpulse,
      int faces) {
    public double utilization() {
      if (gripLimit == 0) {
        return 0;
      }

      return tractionImpulse / gripLimit;
    }
  }

  public record BodyContact(
      int part,
      Vector3 point,
      Vector3 normal,
      int faces,
      double normalImpulse,
      double tangentImpulse) {}

  public record Support(double gap, double normalImpulse, double upwardImpulse) {}

  public record Spatial(
      Vector3 origin,
      Vector3 originVelocity,
      Vector3 center,
      Vector3 centerVelocity,
      double roll,
      double pitch,
      Vector3 angularVelocity,
      Vector3 angularMomentum,
      List<Support> parts,
      List<BodyContact> contacts,
      String firstFault) {
    public Spatial {
      parts = List.copyOf(parts);
      contacts = List.copyOf(contacts);
    }
  }

  public record State(
      Pose pose,
      Velocity fieldVelocity,
      Velocity robotVelocity,
      List<WheelState> wheels,
      Spatial spatial) {
    public State {
      wheels = List.copyOf(wheels);
    }

    public int groundedMask() {
      int mask = 0;

      for (int i = 0; i < 4; i++) {
        if (wheels.get(i).normalImpulse() > 1e-6) {
          mask |= 1 << i;
        }
      }

      return mask;
    }
  }

  private static final class WheelLoad {
    int geom;
    double predicted, normal, traction, along, across;
    int faces;

    void clear() {
      faces = 0;
      predicted = normal = traction = along = across = 0;
    }
  }

  final String name;
  final ChassisSpec spec;
  final Velocity initial;
  private final MujocoWorld arena;
  private final int index;
  private final WheelLoad[] loads = {
    new WheelLoad(), new WheelLoad(), new WheelLoad(), new WheelLoad()
  };
  private final int[] parts;
  private final double[] support;
  private final double[] upward;
  private final List<BodyContact> contacts = new ArrayList<>();
  private List<Input> inputs = Collections.nCopies(4, new Input(0, 0));
  private State state;
  private double yaw;
  private String fault = "";

  SwerveChassis(
      MujocoWorld arena, int index, String name, ChassisSpec spec, Pose pose, Velocity initial) {
    this.arena = arena;
    this.index = index;
    this.name = name;
    this.spec = spec;
    this.initial = initial;
    yaw = pose.yaw();
    parts = new int[spec.contactParts().size()];
    support = new double[parts.length];
    upward = new double[parts.length];
  }

  public void drive(List<Input> commands) {
    if (commands.size() != 4) {
      throw new IllegalArgumentException("每台车需要四组行走和转向转矩");
    }

    inputs = List.copyOf(commands);
  }

  public State state() {
    if (state == null) {
      arena.start();
    }

    return state;
  }

  void bind(Mujoco world, String[] owners) {
    String prefix = "v" + index;

    for (int i = 0; i < 4; i++) {
      loads[i].geom = world.geometry(prefix + "_w" + i);
      owners[loads[i].geom] = name;
    }

    for (int i = 0; i < parts.length; i++) {
      parts[i] = world.geometry(prefix + "_p" + i);
      owners[parts[i]] = name;
    }

    var row = world.car(index);

    if (Math.abs(row.get(38) - spec.massKg()) > 1e-7
        || Math.abs(row.get(39) - spec.inertia()) > 1e-7
        || Math.abs(row.get(15) - row.get(2) - spec.underbody().centerHeight()) > 1e-7) {
      throw new IllegalStateException("模型的质量、偏航惯量或质心与车型不符 " + name);
    }

    publish(world, 0, 0);
  }

  boolean driving(int i) {
    return inputs.get(i).driveNm() != 0;
  }

  void prepare(Mujoco world) {
    Arrays.fill(support, 0);
    Arrays.fill(upward, 0);
    contacts.clear();

    for (int i = 0; i < 4; i++) {
      loads[i].clear();
      var command = inputs.get(i);
      world.torque(index * 4 + i, command.driveNm(), command.steerNm());
    }
  }

  void addWheelLoad(Mujoco world, int contact, int axis, double normal, int faces, double dt) {
    var load = loads[axis];
    int k = contact * Mujoco.TIRE;
    var row = world.tires;
    double force = Math.hypot(row.get(k + 6), row.get(k + 7));

    if ((force - spec.grip(axis) * normal) * dt > 1e-6 || normal == 0 && force != 0) {
      throw new IllegalStateException(
          "切向力超过实际支撑上限 "
              + name
              + " "
              + axis
              + " "
              + force
              + " / "
              + normal
              + " trial "
              + row.get(k + 9)
              + " pre "
              + row.get(k + 1));
    }

    // 同一只轮在坡棱上可能同时压住两个面。先累加各点载荷，发布时按载荷加权求滑速。
    load.predicted += row.get(k + 1);
    load.normal += normal;
    load.traction += force;
    load.along += row.get(k + 2) * normal;
    load.across += row.get(k + 3) * normal;

    if (normal > 0) {
      load.faces |= faces;
    }
  }

  boolean recordBodyContact(
      int geom,
      Vector3 point,
      Vector3 surfaceNormal,
      int faces,
      double normalImpulse,
      double tangentImpulse) {
    for (int i = 0; i < parts.length; i++) {
      if (parts[i] != geom) {
        continue;
      }

      if (normalImpulse > 0) {
        support[i] += normalImpulse;
        upward[i] += normalImpulse * surfaceNormal.z();
        contacts.add(
            new BodyContact(i, point, surfaceNormal, faces, normalImpulse, tangentImpulse));
      }

      return true;
    }

    return false;
  }

  void publish(Mujoco world, double dt, double time) {
    var row = world.car(index);

    for (int i = 0; i < row.capacity(); i++) {
      if (!Double.isFinite(row.get(i))) {
        throw new IllegalStateException("非法物理读数 " + name + " " + time);
      }
    }

    double w = row.get(3), x = row.get(4), y = row.get(5), z = row.get(6);
    double roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
    double pitch = Math.asin(Math.clamp(2 * (w * y - z * x), -1, 1));
    double angle = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));

    // 四元数解出的角度会在 ±π 处跳变。每步只累加最短角差，保留整圈数。
    yaw += Math.IEEEremainder(angle - yaw, 2 * Math.PI);
    var origin = Vector3.at(row, 0);
    var velocity = Vector3.at(row, 7);
    var omega = Vector3.at(row, 10);
    var wheels = new ArrayList<WheelState>(4);
    double min = 1;

    for (int i = 0; i < 4; i++) {
      var a = loads[i];
      int j = 22 + i * 4;
      double gap = world.gap(a.geom);
      min = Math.min(min, gap);
      double along = 0, across = 0;

      if (a.normal > 0) {
        along = a.along / a.normal;
        across = a.across / a.normal;
      }

      wheels.add(
          new WheelState(
              row.get(j),
              row.get(j + 1),
              row.get(j + 2),
              row.get(j + 3),
              along,
              across,
              a.predicted,
              a.normal,
              a.traction * dt,
              spec.grip(i) * a.normal * dt,
              gap,
              a.normal * dt,
              a.faces));
    }

    var supports = new ArrayList<Support>(parts.length);

    for (int i = 0; i < parts.length; i++) {
      double gap = world.gap(parts[i]);
      min = Math.min(min, gap);
      supports.add(new Support(gap, support[i], upward[i]));
    }

    if (!Double.isFinite(min)) {
      throw new IllegalStateException("几何间隙无效 " + name + " " + time);
    }

    if (fault.isEmpty()
        && (Math.max(Math.abs(roll), Math.abs(pitch)) > Math.PI / 6 || min < -.003)) {
      fault = "t=" + time + " gap=" + min + " roll=" + roll + " pitch=" + pitch;
    }

    var spatial =
        new Spatial(
            origin,
            velocity,
            Vector3.at(row, 13),
            Vector3.at(row, 16),
            roll,
            pitch,
            omega,
            Vector3.at(row, 19),
            supports,
            contacts,
            fault);
    double c = Math.cos(yaw);
    double s = Math.sin(yaw);
    state =
        new State(
            new Pose(origin.x(), origin.y(), yaw),
            new Velocity(velocity.x(), velocity.y(), omega.z()),
            new Velocity(
                c * velocity.x() + s * velocity.y(),
                c * velocity.y() - s * velocity.x(),
                omega.z()),
            wheels,
            spatial);
  }
}
