// 构建本次试验的实体地图，核对标签和保险杠净空后再放置车辆。
// 只决定初始状态，后续运动和接触由同一个物理世界推进。
package combata.world;

import combata.impact.ImpactCar;
import combata.installation.ChassisAssembly;
import frc.robot.field.FieldDefinition;
import frc.robot.subsystems.drive.DriveConfig;
import layout.ArenaLayout;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.SwerveChassis;
import org.frcsim.swerve.ChassisSpec;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import practice.Practice;
import seasons.SeasonGeometry;

public record WorldAssembly(
    Field field,
    ArenaLayout layout,
    ChassisSpec spec,
    SwerveChassis car,
    ImpactCar impactCar,
    ChassisSpec impactSpec) {

  public static WorldAssembly build(MujocoWorld world, WorldOptions options, Field nominalField) {
    var physicalField = loadField(options, nominalField);
    var layout = buildLayout(world, options, physicalField);
    var config = DriveConfig.combatA();
    var spec = chassis(config, options);
    var robotStart = place(layout, "Robot", options.initialPose(), spec);
    var car = world.car("Robot", spec, robotStart);
    ImpactCar impactCar = null;
    ChassisSpec impactSpec = null;
    var trial = options.impactTrial();

    if (trial.isPresent()) {
      impactSpec = ChassisAssembly.nominal(config);
      var impactStart = place(layout, "ImpactCar", trial.get().start(), impactSpec);
      var impactBody = world.car("ImpactCar", impactSpec, impactStart);
      impactCar = new ImpactCar(impactBody, impactSpec, trial.get());
    }

    world.start();
    return new WorldAssembly(physicalField, layout, spec, car, impactCar, impactSpec);
  }

  static ChassisSpec chassis(DriveConfig config, WorldOptions options) {
    double massScale = 1;

    if (options.condition().equals("heavy")) {
      massScale = 1.2;
    }

    return ChassisAssembly.build(
        config,
        massScale,
        options.tires().grip(),
        options.tires().wearMm(),
        options.frameClearanceMm() / 1000);
  }

  // 实体标签与车上的名义布局各自持有一份。相机只接收实体那份。
  private static Field loadField(WorldOptions options, Field nominal) {
    var actual = options.definition().loadField();

    if (!actual.equals(nominal)) {
      throw new IllegalArgumentException("名义布局与实体场地不符 " + nominal.getName());
    }

    return actual;
  }

  static ArenaLayout buildLayout(MujocoWorld world, WorldOptions options, Field field) {
    var layout = new ArenaLayout(field.getFieldLength(), field.getFieldWidth(), world);

    if (options.definition() == FieldDefinition.PRACTICE) {
      if (field.getFieldLength() != Practice.LENGTH || field.getFieldWidth() != Practice.WIDTH) {
        throw new IllegalArgumentException("练习场版本与尺寸不符");
      }

      Practice.build(layout, false);
    } else {
      SeasonGeometry.build(
          layout, options.definition().world(), field.getFieldLength(), field.getFieldWidth());
    }

    return layout;
  }

  static Pose place(ArenaLayout layout, String name, Pose2d start, ChassisSpec chassis) {
    layout.checkStart(name, start, chassis.bumper().length(), chassis.bumper().width());
    return new Pose(start.getX(), start.getY(), start.getRotation().getRadians());
  }
}
