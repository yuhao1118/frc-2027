// 固定碰撞试验车的四轮驱动。只给各轮下发有界的行走和转向转矩，不写车身位姿或速度。
// 由试验按时钟传入场地系平移速度和开关。加速、制动、碰撞与空转仍由同一个 MuJoCo 世界求解。
package combata.impact;

import java.util.ArrayList;
import java.util.Collections;
import org.frcsim.physics.SwerveChassis;
import org.frcsim.physics.SwerveChassis.Input;
import org.frcsim.physics.SwerveChassis.State;
import org.frcsim.power.Battery;
import org.frcsim.swerve.ChassisSpec;
import org.wpilib.math.geometry.Translation2d;

final class ImpactDrive {
  private static final double MAX_SPEED = 3;
  private static final double MAX_ACCELERATION = 3;
  private static final double STEER_RATE = 15;
  private static final double IDLE_AMPS = 5;

  private final ChassisSpec spec;
  private final SwerveChassis vehicle;
  private final Battery battery;
  private double angle;
  private double previousStep;

  record Output(
      Translation2d request, double acceleration, double wheelTorqueNm, Battery.State supply) {}

  ImpactDrive(SwerveChassis vehicle, ChassisSpec spec, Battery.Spec source) {
    this.vehicle = vehicle;
    this.spec = spec;
    battery = new Battery(source, 1);
  }

  /** 在每个物理子步前调用一次。禁用后撤掉转矩，保留车身和轮轴惯性。 */
  Output drive(double dt, boolean active, double vx, double vy) {
    if (!(dt > 0 && Double.isFinite(dt) && Double.isFinite(Math.hypot(vx, vy)))) {
      throw new IllegalArgumentException("无效的测试车时间或速度");
    }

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

      if (gain * gap > limit) {
        gain = limit / gap;
      }

      double ax = dx * gain;
      double ay = dy * gain;
      acceleration = Math.hypot(ax, ay);
      double yaw = state.pose().yaw();

      if (speed > .01) {
        double change = Math.IEEEremainder(Math.atan2(vy, vx) - yaw - angle, Math.PI);
        angle += Math.clamp(change, -STEER_RATE * dt, STEER_RATE * dt);
      }

      // 测试车使用独立的简化驱动。按每个真实舵角分配行走力，舵轴同样只能施加有限转矩。
      for (var wheel : state.wheels()) {
        double heading = yaw + wheel.azimuth();
        double along = ax * Math.cos(heading) + ay * Math.sin(heading);
        double drive = along * spec.massKg() * spec.wheelDynamics().radius() / 4;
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

    return new Output(new Translation2d(vx, vy), acceleration, torque, supply);
  }
}
