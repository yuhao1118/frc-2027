// 将底盘实测速度换算为电流需求。
// 按模式选择配电设备，回放不访问硬件。
package frc.robot.subsystems.power;

import frc.robot.Constants.Mode;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PowerState;
import java.util.function.DoubleSupplier;

public final class PowerAssembly {
  private PowerAssembly() {}

  public static PowerManager create(
      Mode mode, PoseState pose, double maxSpeed, PowerState state, DoubleSupplier clock) {
    DoubleSupplier demand =
        () -> {
          var speed = pose.getVelocity();
          double fraction = Math.hypot(speed.vx, speed.vy) / maxSpeed;
          if (!Double.isFinite(fraction)) return PowerConfig.FULL_AMPS;
          return PowerConfig.IDLE_AMPS
              + Math.min(1, fraction) * (PowerConfig.FULL_AMPS - PowerConfig.IDLE_AMPS);
        };
    PowerIO io =
        switch (mode) {
          case COMBAT_A -> new PowerIOReal(PowerConfig.combatA());
          case COMBAT_B -> new PowerIOReal(PowerConfig.combatB());
          case SIM -> new PowerIOSim(demand);
          case REPLAY -> inputs -> {};
        };
    return new PowerManager(io, clock, demand, state);
  }
}
