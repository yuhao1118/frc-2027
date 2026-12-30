// 构建本次试验的实体地图，核对标签和保险杠净空后再放置车辆。
// 只决定初始状态，后续运动和接触由同一个物理世界推进。
package combata.world;

import combata.impact.ImpactCar;
import combata.installation.ChassisAssembly;
import combata.world.WorldOptions.Exercise;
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

  static String defaultStart(Exercise exercise, String condition, FieldDefinition definition) {
    if (exercise == Exercise.PASSAGE) {
      return SeasonGeometry.passage(definition.world());
    }
    if (exercise == Exercise.FIELD) {
      return switch (definition) {
        case PRACTICE -> "-1.691,0.0215,180";
        case CRESCENDO, REBUILT -> "6.2705,0,180";
        case REEFSCAPE -> "6.774,0,180";
      };
    }
    if (exercise == Exercise.PATHFIND || exercise == Exercise.THREE_POST) {
      return switch (definition) {
        case PRACTICE -> {
          if (exercise == Exercise.THREE_POST || condition.equals("avoid")) {
            yield "7.059,0.0215,180";
          }
          yield "3.259,0.0215,180";
        }
        case CRESCENDO -> "6.0205,.0555,180";
        case REEFSCAPE -> "6.524,-.024,180";
        case REBUILT -> "6.0205,-.0155,180";
      };
    }

    return switch (exercise) {
      case POWER, ENDURANCE -> "7.009,3.0215,180";
      case OPTICS -> "4.059,0.1215,180";
      case RESPONSE -> "4.259,2.0215,180";
      case GRIP -> "6.859,1.5215,180";
      case CONTACT -> "2.059,0.0215,180";
      case VISION, POWER_CYCLE -> "6.259,3.0215,180";
      case TOUR -> "5.259,0.0215,180";
      case NORTH -> "3.009,-1.7785,180";
      case RAMP ->
          switch (condition) {
            case "push" -> "-1.741,-3.1285,180";
            case "reverse" -> "-7.241,-3.1285,180";
            case "edge" -> "-0.241,-2.4785,180";
            case "over", "around" -> "3.259,0.0215,180";
            default -> "-0.241,-3.1285,180";
          };
      default ->
          switch (definition) {
            case PRACTICE -> "6.259,2.0215,180";
            case CRESCENDO -> "6.2705,2.1055,180";
            case REEFSCAPE -> "6.774,2.026,180";
            case REBUILT -> "6.2705,2.0345,180";
          };
    };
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
