// 供陪练车使用的简化四轮驱动。只给各轮下发有界的行走和转向转矩，不写车身位姿或速度。
// 由宿主传入场地系平移速度和开关。加速、制动、碰撞与空转仍由同一个 MuJoCo 世界 求解。
package org.frcsim.defense;

import java.util.ArrayList;
import java.util.Collections;
import org.frcsim.physics.ChassisSpec;
import org.frcsim.physics.SwerveChassis;
import org.frcsim.physics.SwerveChassis.Input;
import org.frcsim.physics.SwerveChassis.State;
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
    var inputs = new ArrayList<Input>(4);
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
      // 以 0.2 秒跟上平移目标的请求，先受电池和加速上限约束。
      double gain = 5;
      if (gain * gap > limit) gain = limit / gap;
      double ax = dx * gain;
      double ay = dy * gain;
      acceleration = Math.hypot(ax, ay);
      double yaw = state.pose().yaw();
      if (speed > .01) {
        double change = Math.IEEEremainder(Math.atan2(vy, vx) - yaw - angle, Math.PI);
        angle += Math.clamp(change, -STEER_RATE * dt, STEER_RATE * dt);
      }
      // 对手没有车上的控制器。按每个真实舵角分配行走力，舵轴同样只能施加有限转矩。
      for (var wheel : state.wheels()) {
        double heading = yaw + wheel.azimuth();
        double along = ax * Math.cos(heading) + ay * Math.sin(heading);
        double drive = along * spec.massKg() * spec.wheelRadius() / 4;
        double error = Math.IEEEremainder(angle - wheel.azimuth(), Math.PI);
        double rate = Math.clamp(25 * error, -STEER_RATE, STEER_RATE);
        double steer = Math.clamp(5 * (rate - wheel.steerRate()), -18, 18);
        inputs.add(new Input(drive, steer));
        torque += drive / 4;
        // 训练假设。两轴正功按 80% 效率，另计铜损。负功不回充。
        double watts =
            Math.max(0, drive * wheel.radiansPerSecond()) + Math.max(0, steer * wheel.steerRate());
        amps += (watts / .8 + 3 * drive * drive + .20 * steer * steer) / Math.max(1, bus.volts());
      }
    } else {
      vx = 0;
      vy = 0;
      inputs.addAll(Collections.nCopies(4, new Input(0, 0)));
    }
    vehicle.drive(inputs);
    var supply = battery.advance(previousStep, amps);
    previousStep = dt;
    return new Output(vx, vy, acceleration, torque, angle, supply);
  }
}
