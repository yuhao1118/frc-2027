// 普通测试仅接已创建的四轮设备。与整车一样五个物理步更新一次设备。
// 允许把左前电机反装，保留控制器原始配置，用轮轴真实行程识别接线错误。
package combata.installation;

import combata.world.PhysicsLoop;
import combata.world.PhysicsLoop.Sample;
import combata.world.WorldOptions.Tires;
import ctre.PhoenixSwerve;
import ctre.PhoenixSwerve.Mount;
import ctre.PhoenixSwerve.Wheel;
import frc.robot.generated.TunerConstants6766;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.drive.DriveIOSim;
import java.util.ArrayList;
import java.util.List;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.SwerveChassis;
import org.frcsim.physics.SwerveChassis.State;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.system.Notifier;

public final class DriveRig implements AutoCloseable {
  private final MujocoWorld world = new MujocoWorld(PhysicsLoop.STEP);
  private final SwerveChassis car;
  private final PhoenixSwerve ports;
  private final Notifier notifier;
  private volatile State state;

  public DriveRig(DriveIOSim io, Pose2d pose) {
    this(io, pose, false);
  }

  public DriveRig(DriveIOSim io, Pose2d pose, boolean reversed) {
    var config = DriveConfig.combatA();
    var spec = ChassisAssembly.nominal(config);

    // 反装时用无摩擦地面隔离其余三轮的拖动。
    if (reversed) {
      spec = ChassisAssembly.build(config, 1, new Tires(0, 0), .10);
      ports = reverseFirst(io.ports());
    } else {
      ports = MotorWiring.drive(io.ports());
    }

    car =
        world.car(
            "Robot", spec, new Pose(pose.getX(), pose.getY(), pose.getRotation().getRadians()));
    state = car.state();
    ports.writeSensors(state, PhysicsLoop.PERIOD);
    notifier = new Notifier(this::tick);
    notifier.startPeriodic(PhysicsLoop.PERIOD);
  }

  private void tick() {
    car.drive(ports.readOutputs(SystemcoreSim.getVInVoltage()));

    for (int step = 0; step < 5; step++) {
      world.step();
    }

    state = car.state();
    ports.writeSensors(state, PhysicsLoop.PERIOD);
  }

  public Pose2d pose() {
    return Sample.bumperPose(state);
  }

  public ChassisVelocities velocity() {
    return Sample.robotRelativeVelocity(state);
  }

  public double travel(int i) {
    return state.wheels().get(i).radians()
        * DriveConfig.combatA().model().module().wheelRadiusMeters();
  }

  private static PhoenixSwerve reverseFirst(DriveIOSim.Ports devices) {
    var configs =
        List.of(
            TunerConstants6766.FrontLeft,
            TunerConstants6766.FrontRight,
            TunerConstants6766.BackLeft,
            TunerConstants6766.BackRight);
    var wheels = new ArrayList<Wheel>();
    var motor = DCMotor.getKrakenX60Foc(1);

    for (int i = 0; i < 4; i++) {
      var c = configs.get(i);
      var p = devices.modules().get(i);
      var mount = Mount.nominal(c);

      if (i == 0) {
        mount =
            new Mount(
                !mount.driveClockwise(),
                mount.steerClockwise(),
                mount.encoderClockwise(),
                mount.encoderOffsetTurns());
      }

      wheels.add(new Wheel(p.drive(), p.steer(), p.encoder(), c, mount, motor, motor));
    }

    return new PhoenixSwerve(devices.pigeon(), wheels);
  }

  @Override
  public void close() {
    notifier.close();
    world.close();
  }
}
