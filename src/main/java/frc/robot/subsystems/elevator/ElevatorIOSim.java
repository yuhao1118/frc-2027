// 电梯仿真 IO：继承 ElevatorIOPhoenix，复用配置、请求和信号读取。
// 只模拟机构物理：两台控制器的输出电压驱动 ElevatorSim，位置和速度回填给设备；闭环由 CTRE 仿真执行。
// 上电时电梯在行程中部、转子读数带零位偏置，复位经过真实 IO 和官方设备仿真完成；堵转电流由官方仿真算出。
package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import frc.robot.Constants;
import frc.robot.lib.hardware.ctre.TalonFXLimitWriter;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;

/** 电梯仿真 IO：两台 TalonFXSimState 的输出驱动同一个 ElevatorSim，转子位置和速度回填两台设备。 */
public final class ElevatorIOSim extends ElevatorIOPhoenix {
  // 上电时电梯在行程中部，不在复位起点。
  private static final double SIM_START_METERS = 0.6;
  // 上电时转子传感器的零位未知：读数比真实位置高这么多。
  private static final double SIM_SENSOR_OFFSET_METERS = 0.3;

  @FunctionalInterface
  public interface Loads {
    void sample(double supplyVolts, TalonFXSimState leader, TalonFXSimState follower);
  }

  private final Loads loads;
  private final ElevatorSim elevatorSim;
  // Orientation 按机械安装固定：leader 顺时针为正，follower 与 leader 反向。
  private final TalonFXSimState leaderSim;
  private final TalonFXSimState followerSim;

  public ElevatorIOSim(ElevatorConfig config, TalonFXLimitWriter limitWriter) {
    this(config, limitWriter, null);
  }

  public ElevatorIOSim(ElevatorConfig config, TalonFXLimitWriter limitWriter, Loads loads) {
    super(config, limitWriter);
    this.loads = loads;
    leaderSim = leader.getSimState();
    leaderSim.Orientation = ChassisReference.Clockwise_Positive;
    followerSim = follower.getSimState();
    followerSim.Orientation = ChassisReference.CounterClockwise_Positive;
    leaderSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    followerSim.setMotorType(TalonFXSimState.MotorType.KrakenX60);
    elevatorSim =
        new ElevatorSim(
            motorFor(config),
            config.gearing(),
            config.carriageMassKg(),
            config.spoolRadiusMeters(),
            config.minMeters(),
            config.maxMeters(),
            config.gravity(),
            SIM_START_METERS);
  }

  // 多电机叠加用 DCMotor 工厂；KrakenX60Foc 对应 FOC 电机模型。
  private static DCMotor motorFor(ElevatorConfig config) {
    return switch (config.motorModel()) {
      case "KrakenX60Foc" -> DCMotor.getKrakenX60Foc(config.motorCount());
      case "KrakenX60" -> DCMotor.getKrakenX60(config.motorCount());
      case "Falcon500" -> DCMotor.getFalcon500(config.motorCount());
      default -> throw new IllegalArgumentException("Unsupported motor " + config.motorModel());
    };
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    double supplyVolts = RobotController.getBatteryVoltage();
    var leaderStatus = leaderSim.setSupplyVoltage(supplyVolts);
    var followerStatus = followerSim.setSupplyVoltage(supplyVolts);
    if (loads != null) {
      if (!leaderStatus.isOK() || !followerStatus.isOK())
        throw new IllegalStateException("电梯模拟供电写入失败 " + leaderStatus + " / " + followerStatus);
      loads.sample(supplyVolts, leaderSim, followerSim);
    }

    // 两台控制器共同驱动同一个负载，等效输入是两者 chassis-frame 输出电压的平均值。
    double combinedVolts = (leaderSim.getMotorVoltage() + followerSim.getMotorVoltage()) / 2;
    elevatorSim.setInputVoltage(combinedVolts);
    elevatorSim.update(Constants.LOOP_PERIOD_SECONDS);

    // 物理真值 → 机构转数 → 转子转数；符号由两台设备各自的 Orientation 处理。
    // 回填时加上零位偏置：模拟上电时转子传感器的零位未知，读数比真实位置高；复位时 setPosition 抵消它。
    double readingMeters = elevatorSim.getPosition() + SIM_SENSOR_OFFSET_METERS;
    double rotorRotations = readingMeters / config.metersPerMechRotation() * config.gearing();
    double rotorRps = elevatorSim.getVelocity() / config.metersPerMechRotation() * config.gearing();
    leaderSim.setRawRotorPosition(rotorRotations);
    leaderSim.setRotorVelocity(rotorRps);
    followerSim.setRawRotorPosition(rotorRotations);
    followerSim.setRotorVelocity(rotorRps);
    super.updateInputs(inputs);
  }
}
