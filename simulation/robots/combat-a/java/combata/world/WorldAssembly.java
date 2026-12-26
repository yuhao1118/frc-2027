// 构建本次试验的实体地图，核对标签和保险杠净空后再放置车辆。
// 只决定初始状态，后续运动和接触由同一个物理世界推进。
package combata.world;

import combata.impact.ImpactCar;
import combata.installation.ChassisAssembly;
import combata.world.WorldOptions.Exercise;
import frc.robot.field.FieldAssembly;
import frc.robot.field.Season;
import frc.robot.subsystems.drive.DriveConfig;
import layout.ArenaLayout;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.SwerveChassis;
import org.frcsim.swerve.ChassisSpec;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import practice.Practice;
import practice.PracticeStart;
import seasons.SeasonGeometry;

public record WorldAssembly(
    Field field,
    ArenaLayout layout,
    ChassisSpec spec,
    SwerveChassis car,
    ImpactCar impactCar,
    ChassisSpec impactSpec) {

  public static WorldAssembly build(MujocoWorld world, WorldOptions options, Field nominalField) {
    var actual = loadField(options, nominalField);
    var layout = buildLayout(world, options, actual);
    var config = DriveConfig.combatA();
    var spec = chassis(config, options);
    var car = world.car("Robot", spec, place(layout, "Robot", options.initialPose(), spec));
    ImpactCar impactCar = null;
    ChassisSpec nominal = null;
    var trial = options.impactTrial();
    if (trial.isPresent()) {
      nominal = ChassisAssembly.nominal(config);
      var start = place(layout, "ImpactCar", trial.get().start(), nominal);
      var body = world.car("ImpactCar", nominal, start);
      impactCar = new ImpactCar(body, nominal, trial.get());
    }
    world.start();
    return new WorldAssembly(actual, layout, spec, car, impactCar, nominal);
  }

  static ChassisSpec chassis(DriveConfig config, WorldOptions options) {
    double massScale = 1;
    if (options.condition().equals("heavy")) massScale = 1.2;
    return ChassisAssembly.build(
        config,
        massScale,
        options.tires().grip(),
        options.tires().wearMm(),
        options.frameClearanceMm() / 1000);
  }

  static String defaultStart(
      Exercise exercise, String condition, String world, PracticeStart course) {
    if (course != null) return course.start().x() + "," + course.start().y() + ",0";
    String start =
        switch (exercise) {
          case POWER, ENDURANCE -> "1.25,1,0";
          case OPTICS -> "4.2,3.9,0";
          case RESPONSE -> "4,2,0";
          case GRIP -> "1.4,2.5,0";
          case CONTACT -> "6.2,4,0";
          case FIELD -> "9.95,4,0";
          case OBSTACLE -> "5,4,0";
          case TOUR -> "3,4,0";
          case NORTH -> "5.25,5.80,0";
          case RAMP ->
              switch (condition) {
                case "push" -> "10,7.15,0";
                case "reverse" -> "15.50,7.15,0";
                case "edge" -> "8.50,6.50,0";
                case "over", "around" -> "5,4,0";
                default -> "8.50,7.15,0";
              };
          default -> "2,2,0";
        };
    if (!world.equals("practice")) {
      if (exercise == Exercise.PASSAGE) start = SeasonGeometry.passage(world);
      if (exercise == Exercise.FIELD)
        start = "2," + Season.forWorld(world).layout().width / 2 + ",0";
    }
    return start;
  }

  // 实体标签与车上的名义布局各自持有一份。相机只接收实体那份。
  private static Field loadField(WorldOptions options, Field nominal) {
    Field actual;
    if (options.world().equals("practice"))
      actual = FieldAssembly.practiceField(options.shortCourse());
    else actual = Field.loadField(Season.forWorld(options.world()).layout());
    if (!actual.getName().equals(nominal.getName())
        || actual.getFieldLength() != nominal.getFieldLength()
        || actual.getFieldWidth() != nominal.getFieldWidth()
        || !actual.getTags().equals(nominal.getTags())) {
      throw new IllegalArgumentException("名义布局与实体场地不符 " + nominal.getName());
    }
    return actual;
  }

  static ArenaLayout buildLayout(MujocoWorld world, WorldOptions options, Field field) {
    var layout = new ArenaLayout(field.getFieldLength(), field.getFieldWidth(), world);
    if (options.world().equals("practice")) {
      if (field.getFieldLength() != Practice.LENGTH || field.getFieldWidth() != Practice.WIDTH)
        throw new IllegalArgumentException("练习场版本与尺寸不符");
      Practice.build(
          layout,
          options.exercise() == Exercise.BLOCKED,
          options.exercise() == Exercise.COURSE_BLOCKED);
    } else {
      SeasonGeometry.build(layout, options.world(), field.getFieldLength(), field.getFieldWidth());
    }
    return layout;
  }

  static Pose place(ArenaLayout layout, String name, Pose2d start, ChassisSpec chassis) {
    layout.checkStart(name, start, chassis.bumper().length(), chassis.bumper().width());
    return new Pose(start.getX(), start.getY(), start.getRotation().getRadians());
  }
}
