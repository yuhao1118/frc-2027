// 供陪练车使用的简化四轮驱动。只给各轮下发有界的舵角和转矩，不写车身位姿或速度。
// 由宿主传入场地系平移速度和开关。加速、制动、碰撞与空转仍由同一个 Arena 求解。
package org.frcsim;

import java.util.Collections;
import org.frcsim.SwerveChassis.Input;
import org.frcsim.SwerveChassis.State;
import org.frcsim.power.Battery;

public final class DefenderDrive {
  public static final double MAX_SPEED = 3;
  public static final double MAX_ACCELERATION = 3;
  private static final double STEER_RATE = 15;
  private static final double IDLE_AMPS = 5;
  private final ChassisSpec spec;
  private final SwerveChassis vehicle;
  private final Battery battery;
  private double angle;
  private double previousStep;

  public record Output(
      double requestX,
      double requestY,
      double acceleration,
      double wheelTorqueNm,
      double angle,
      Battery.State supply) {}

  public DefenderDrive(SwerveChassis vehicle, ChassisSpec spec, Battery.Spec source) {
    this.vehicle = vehicle;
    this.spec = spec;
    battery = new Battery(source, 1);
  }

  /** 在每个物理子步前调用一次。禁用后撤掉转矩，保留车身和轮轴惯性。 */
  public Output drive(double dt, boolean active, double vx, double vy) {
    if (!(dt > 0 && Double.isFinite(dt) && Double.isFinite(Math.hypot(vx, vy))))
      throw new IllegalArgumentException("无效的陪练车时间或速度");
    State state = vehicle.state();
    var bus = battery.state();
    double torque = 0;
    double acceleration = 0;
    double amps = IDLE_AMPS;
    if (active && bus.usable()) {
      double speed = Math.hypot(vx, vy);
      if (speed > MAX_SPEED) {
        vx *= MAX_SPEED / speed;
        vy *= MAX_SPEED / speed;
      }
      var velocity = state.fieldVelocity();
      double dx = vx - velocity.vx();
      double dy = vy - velocity.vy();
      double gap = Math.hypot(dx, dy);
      double limit = MAX_ACCELERATION * Math.min(1, bus.volts() / 12);
      // 请求在 0.2 s 内跟上，先限制平移加速度。车轮按下一小步的行驶方向转舵。
      double gain = 5;
      if (gain * gap > limit) gain = limit / gap;
      double ax = dx * gain;
      double ay = dy * gain;
      acceleration = Math.hypot(ax, ay);
      double yaw = state.pose().yaw();
      double nextX = velocity.vx() + ax * dt;
      double nextY = velocity.vy() + ay * dt;
      if (Math.hypot(nextX, nextY) > 1e-6) {
        double change = Math.IEEEremainder(Math.atan2(nextY, nextX) - yaw - angle, Math.PI);
        angle += Math.clamp(change, -STEER_RATE * dt, STEER_RATE * dt);
      }
      // 正向和反向共用一根轴。每轮只取纵向分量，侧向由轮胎摩擦圆约束。
      double along = ax * Math.cos(yaw + angle) + ay * Math.sin(yaw + angle);
      torque = along * spec.massKg() * spec.wheelRadius() / 4;
      // 训练假设：机械效率 80%，每轮铜耗以 3 W/(N·m)² 估算，负功不回充。
      for (var wheel : state.wheels()) {
        double watts = Math.max(0, torque * wheel.radiansPerSecond()) / .8 + 3 * torque * torque;
        amps += watts / Math.max(1, bus.volts());
      }
    } else {
      vx = 0;
      vy = 0;
    }
    vehicle.drive(Collections.nCopies(4, new Input(angle, torque)));
    var supply = battery.advance(previousStep, amps);
    previousStep = dt;
    return new Output(vx, vy, acceleration, torque, angle, supply);
  }
}
