// 只从四轮反力和 MuJoCo 返回的整车质心检查质量账与摆臂方向。
// 预期值用手算静矩和支撑多边形推算，不读取 MJCF 生成器的惯量合并结果。
package subzero;

import static org.junit.jupiter.api.Assertions.*;

import combata.installation.ChassisAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import java.util.Collections;
import java.util.List;
import org.frcsim.physics.BodySpec;
import org.frcsim.physics.BodySpec.Inertia;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.MujocoWorld.Velocity;
import org.frcsim.physics.SwerveChassis;
import org.frcsim.physics.SwerveChassis.Input;
import org.frcsim.physics.Vector3;
import org.frcsim.swerve.ChassisSpec;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

public class SubzeroModelTest {
  /** 第一个力学里程碑。把朝上的整臂等效为随滑架运动的固定负载，底座含收起的 intake。 */
  public static ChassisSpec liftRig(double height) {
    var load =
        ElevatorModel.carriage().plus(Inertia.box(3.8, new Vector3(.185, 0, .633), .22, .10, .53));
    var spec = ChassisModel.assemble(DRIVE, List.of(ElevatorModel.lift(height, load, List.of())));
    var fixed = spec.structure();
    var base =
        BodySpec.base(
            fixed.inertia().plus(Inertia.box(4, new Vector3(.2752, 0, .32645), .21, .54, .26)),
            fixed.shapes(),
            fixed.children());
    return DRIVE.assemble(spec.bumper(), spec.guards(), base);
  }

  private static final double G = 9.81;
  private static final ChassisSpec DRIVE = ChassisAssembly.nominal(DriveConfig.combatA());
  private static final Pose ORIGIN = new Pose(0, 0, 0);
  private static final double MASS = 63.5;

  private static void balance(SwerveChassis car, double arm) {
    car.axis(ElevatorModel.STAGE).apply(18 * G);
    car.axis(ArmModel.PIVOT).apply((1.7 * .26 + 2.1 * .5334) * G * Math.sin(arm));
    car.axis(IntakeModel.PIVOT).apply(4 * .055 * G);
  }

  @ParameterizedTest
  @ValueSource(doubles = {.2, 1.1, 1.397})
  void supportsAndCenter(double height) {
    for (double arm : List.of(Math.PI, Math.toRadians(130), Math.toRadians(-130))) {
      var spec = SubzeroModel.assemble(DRIVE, height, arm, 0);
      assertEquals(MASS, spec.massKg(), .001);
      try (var world = new MujocoWorld(.001)) {
        var car = world.car("SubZero", spec, ORIGIN);
        balance(car, arm);
        double total = 0, x = 0, y = 0;
        double meanX = 0, meanY = 0, meanZ = 0;
        double[] loads = new double[4];
        for (int n = 0; n < 1000; n++) {
          world.step();
          if (n < 500) {
            continue;
          }
          assertTrue(
              car.state().partContacts().isEmpty(), () -> car.state().partContacts().toString());
          var body = car.state().spatial();
          meanX += (body.center().x() - body.origin().x()) / 500;
          meanY += (body.center().y() - body.origin().y()) / 500;
          meanZ += (body.center().z() - body.origin().z()) / 500;
          for (int i = 0; i < 4; i++) {
            double f = car.state().wheels().get(i).normalNewtons() / 500;
            loads[i] += f;
            total += f;
            x += f * spec.wheels().get(i).x();
            y += f * spec.wheels().get(i).y();
          }
        }
        var state = car.state().spatial();
        double armMoment = 1.7 * .26 + 2.1 * .5334;
        double expectedY = -armMoment * Math.sin(arm) / MASS;
        double expectedX =
            (-6.3 * .19
                    - 5.1 * .08
                    - 8 * .056
                    + 3.2 * .025
                    + 3.8 * .0889
                    + 1.7 * .03
                    + 2.1 * .15
                    + 4 * (.3302 - .055))
                / MASS;
        double fixedZ =
            6.3 * .12
                + 6.3 * .17
                + 5.1 * .14
                + 5.6 * .21
                + 8 * .54
                + 4 * 2.6 * .114
                + 5.6 * .19
                + 1.2 * .0508;
        double expectedZ =
            (fixedZ
                    + 4 * (.542 + height / 2)
                    + 7 * (.22225 + height)
                    - armMoment * Math.cos(arm)
                    + 4 * (.17145 + .155))
                / MASS;
        System.out.printf(
            "h %.3f arm %.1f center %s N %.2f My %.3f Mx %.3f%n",
            height, Math.toDegrees(arm), state.center(), total, x, y);
        System.out.printf(
            "mean center %.6f %.6f %.6f loads FL FR BL BR %.2f %.2f %.2f %.2f%n",
            meanX, meanY, meanZ, loads[0], loads[1], loads[2], loads[3]);
        if (arm != Math.PI) {
          assertTrue((loads[0] + loads[2] - loads[1] - loads[3]) * arm < 0);
        }
        assertEquals(expectedX, meanX, .002);
        assertEquals(expectedY, meanY, .002);
        assertEquals(expectedZ, meanZ, .002);
        assertEquals(MASS * G, total, .01 * MASS * G);
        assertEquals(expectedX, x / total, .006);
        assertEquals(expectedY, y / total, .006);
        assertEquals("", state.firstFault());
      }
    }
  }

  @Test
  void rotatedStartAndDeployment() {
    var spec = SubzeroModel.assemble(DRIVE, 1.1, Math.PI, 0);
    try (var world = new MujocoWorld(.001)) {
      // 平地留有约 20 mm 间隙，窄台阶使下方滚轮承担反力。
      world.box(
          "step", new Pose(1 + .53 * Math.cos(.9), 2 + .53 * Math.sin(.9), .9), .10, .40, 0, .026);
      var car = world.car("test", spec, new Pose(1, 2, .9));
      balance(car, Math.PI);
      car.axis(IntakeModel.PIVOT).apply(8);
      boolean hit = false;
      for (int i = 0; i < 1100; i++) {
        world.step();
        for (var h : car.state().partContacts()) {
          if (h.first().equals("center_roller") && h.second().equals("step") && h.impulse() > 0) {
            hit = true;
          }
        }
      }
      assertTrue(hit);
      assertTrue(car.axis(IntakeModel.PIVOT).read().position() > 2.1);
    }
  }

  private record Braking(
      double peak,
      double mean,
      double decel,
      double min,
      double speed,
      double slip,
      boolean lifted) {}

  private static Braking brake(ChassisSpec spec, double dt, double torque) {
    try (var world = new MujocoWorld(dt)) {
      var car = world.car("brake", spec, ORIGIN, new Velocity(3, 0, 0));
      if (spec.structure().children().size() > 1) {
        balance(car, Math.PI);
      }
      var stage = spec.structure().children().getFirst();
      var carriage = stage.children().getFirst();
      double moving = carriage.inertia().mass();
      for (var body : carriage.children()) {
        moving += body.inertia().mass();
      }
      car.axis(ElevatorModel.STAGE).apply((stage.inertia().mass() + 2 * moving) * G);
      for (int i = 0; i < Math.round(.35 / dt); i++) {
        world.step();
      }
      var initial = car.state();
      double base =
          initial.wheels().get(0).normalNewtons() + initial.wheels().get(1).normalNewtons();
      double speed = initial.spatial().centerVelocity().x();
      double max = 0, mean = 0, min = 1000, start = 0, slip = 0;
      int samples = 0;
      int[] free = new int[4];
      boolean lifted = false;
      car.drive(Collections.nCopies(4, new Input(-torque, 0)));
      for (int i = 0; i < Math.round(.19 / dt); i++) {
        if (i == Math.round(.09 / dt)) {
          start = car.state().spatial().centerVelocity().x();
        }
        world.step();
        var wheels = car.state().wheels();
        double front = wheels.get(0).normalNewtons() + wheels.get(1).normalNewtons();
        max = Math.max(max, front - base);
        if (i >= Math.round(.09 / dt)) {
          samples++;
          mean += front - base;
        }
        for (int n = 0; n < 4; n++) {
          var w = wheels.get(n);
          min = Math.min(min, w.normalNewtons());
          slip = Math.max(slip, Math.abs(w.longitudinalSlip()));
          if (w.gap() > .0001 && w.normalImpulse() < 1e-7) {
            free[n]++;
          } else {
            free[n] = 0;
          }
          if (free[n] * dt >= .003) {
            lifted = true;
          }
        }
      }
      double decel = (start - car.state().spatial().centerVelocity().x()) / (samples * dt);
      var result = new Braking(max, mean / samples, decel, min, speed, slip, lifted);
      System.out.printf(
          "brake dt %.4f z %.4f kg %.1f mu %.3f tau %.1f %s wheel %.2f gap %.5f q %s%n",
          dt,
          spec.underbody().centerHeight(),
          spec.massKg(),
          spec.friction(),
          torque,
          result,
          car.state().wheels().getLast().radiansPerSecond(),
          car.state().wheels().getLast().gap(),
          car.state().attitude());
      if (lifted) {
        // 撤掉轮端制动力矩，记录离地轮恢复承载，不能把打滑或支架触地计成轮子着地。
        car.drive(Collections.nCopies(4, new Input(0, 0)));
        int grounded = 0;
        for (int j = 0; j < Math.round(.65 / dt); j++) {
          world.step();
          var q = car.state().attitude();
          assertTrue(1 - 2 * (q.x() * q.x() + q.y() * q.y()) > .98);
          if (car.state().groundedMask() == 15) {
            grounded++;
          } else {
            grounded = 0;
          }
          if (grounded * dt >= .03) {
            break;
          }
        }
        assertTrue(grounded * dt >= .03);
        assertTrue(car.state().partContacts().isEmpty());
      }
      return result;
    }
  }

  @Test
  void brakingTransfersMoreWeightAtHeight() {
    for (boolean rig : List.of(true, false)) {
      Braking previousLow = null, previousHigh = null;
      for (double dt : List.of(.001, .0005)) {
        ChassisSpec low = SubzeroModel.assemble(DRIVE, .2, Math.PI, 0);
        ChassisSpec high = SubzeroModel.assemble(DRIVE, 1.397, Math.PI, 0);
        if (rig) {
          low = liftRig(.2);
          high = liftRig(1.397);
        }
        var a = brake(low, dt, 3.2);
        var b = brake(high, dt, 3.2);
        assertFalse(a.lifted || b.lifted);
        assertEquals(a.speed, b.speed, .02);
        assertEquals(a.decel, b.decel, .10);
        assertTrue(a.decel > 2 && b.mean > a.mean);
        double expected = MASS * b.decel * (1.197 * 9 / MASS) / (2 * DRIVE.wheels().getFirst().x());
        assertEquals(expected, b.mean - a.mean, .12 * expected);
        if (previousLow != null) {
          assertEquals(previousLow.peak, a.peak, .05 * a.peak);
          assertEquals(previousHigh.peak, b.peak, .05 * b.peak);
        }
        previousLow = a;
        previousHigh = b;
      }
    }
  }

  private static ChassisSpec grip(double friction) {
    var d = DRIVE;
    return new ChassisSpec(
        d.massKg(),
        d.inertia(),
        d.bumper(),
        d.wheelRadius(),
        d.wheelInertia(),
        friction,
        d.bearingDragNm(),
        d.bumperFriction(),
        d.steerInertia(),
        d.steerDragNm(),
        d.tire(),
        d.wheels(),
        d.underbody());
  }

  @Test
  void slipAndLiftAreDifferent() {
    Braking previousLow = null, previousHigh = null;
    for (double step : List.of(.001, .0005)) {
      var low = brake(SubzeroModel.assemble(grip(.18), 1.397, Math.PI, 0), step, 12);
      var high = brake(SubzeroModel.assemble(grip(1.7), 1.397, Math.PI, 0), step, 12);
      assertTrue(low.slip > 2);
      assertFalse(low.lifted);
      assertTrue(high.decel > low.decel * 2);
      assertTrue(high.lifted);
      if (previousLow != null) {
        assertEquals(previousLow.peak, low.peak, .05 * low.peak);
        assertEquals(previousHigh.peak, high.peak, .05 * high.peak);
      }
      previousLow = low;
      previousHigh = high;
    }
  }

  @ParameterizedTest
  @ValueSource(ints = {1, -1})
  void armBrakingReversesTheReaction(int side) {
    try (var world = new MujocoWorld(.001)) {
      double angle = side * Math.PI;
      var car = world.car("arm", SubzeroModel.assemble(DRIVE, 1.1, angle, 0), ORIGIN);
      balance(car, angle);
      for (int i = 0; i < 500; i++) {
        world.step();
      }
      var arm = car.axis(ArmModel.PIVOT);
      arm.apply(-side * 16);
      for (int i = 0; i < 160; i++) {
        world.step();
      }
      double v = arm.read().velocity();
      double moment = side * sideLoad(car);
      arm.apply(side * 30);
      for (int i = 0; i < 30; i++) {
        world.step();
      }
      double after = side * sideLoad(car);
      System.out.printf(
          "side %d load difference %.1f -> %.1f N speed %.2f -> %.2f rad/s%n",
          side, moment, after, v, arm.read().velocity());
      assertTrue(v * side < -1);
      assertTrue((arm.read().velocity() - v) * side > .4);
      assertTrue(moment * after < 0 && Math.abs(after - moment) > 100);
      assertTrue(car.state().partContacts().isEmpty());
    }
  }

  private static double sideLoad(SwerveChassis car) {
    var w = car.state().wheels();
    return w.get(0).normalNewtons()
        + w.get(2).normalNewtons()
        - w.get(1).normalNewtons()
        - w.get(3).normalNewtons();
  }

  @Test
  void openingsAndFrameKeepIndependentClearances() {
    var spec = SubzeroModel.assemble(DRIVE);
    assertEquals(.301361, spec.wheels().getFirst().x(), .00001);
    assertEquals(.301361, spec.wheels().getFirst().y(), .00001);
    assertEquals(.0508, spec.wheelRadius(), .00001);
    assertEquals(
        .0889,
        spec.structure()
            .children()
            .getFirst()
            .children()
            .getFirst()
            .children()
            .getFirst()
            .origin()
            .x());
    assertEquals(.3302, spec.structure().children().getLast().origin().x());
    // 2 mm 直径的留出探针。边界值故意不从被测几何反推。
    assertTrue(touches(spec, .35, .235, .04));
    assertFalse(touches(spec, .31, .235, .04));
    assertFalse(touches(spec, 0, 0, .135));
    assertFalse(touches(spec, .35, 0, .098));
    assertTrue(touches(spec, .35, 0, .102));
    assertTrue(touches(spec, .351, 0, .135));
    assertFalse(touches(spec, .403, 0, .124));
    assertTrue(touches(spec, .403, 0, .135));
    assertTrue(touches(spec, .443, .443, .135));
    assertFalse(touches(spec, .452, .443, .135));
    try (var world = new MujocoWorld(.001)) {
      world.box("left wall", new Pose(0, .457, 0), 2, .01);
      world.box("right wall", new Pose(0, -.457, 0), 2, .01);
      world.car("through", spec, ORIGIN);
      world.start();
    }
    try (var world = new MujocoWorld(.001)) {
      world.box("narrow", new Pose(0, .453, 0), 2, .01);
      assertThrows(IllegalArgumentException.class, () -> world.car("blocked", spec, ORIGIN));
    }
  }

  private static boolean touches(ChassisSpec spec, double x, double y, double z) {
    for (var part : spec.contactParts()) {
      double dx = Math.max(0, Math.abs(x - part.x()) - part.length() / 2);
      double dy = Math.max(0, Math.abs(y - part.y()) - part.width() / 2);
      double dz = Math.max(0, Math.max(part.bottom() - z, z - part.bottom() - part.thickness()));
      if (dx * dx + dy * dy + dz * dz <= 1e-6) {
        return true;
      }
    }
    return false;
  }

  @Test
  void initialToolCannotStartInsideAnObstacle() {
    try (var world = new MujocoWorld(.001)) {
      world.box("post", new Pose(.334, -.54, 0), .03, .03);
      world.car("swept", SubzeroModel.assemble(DRIVE, .3, Math.PI / 2, 0), ORIGIN);
      var error = assertThrows(IllegalStateException.class, world::start);
      assertTrue(error.getMessage().contains("arm_far"), error::getMessage);
    }
  }

  private static BodySpec withMass(BodySpec part, Inertia mass, BodySpec... children) {
    return new BodySpec(
        part.name(), part.origin(), part.joint(), mass, part.shapes(), List.of(children));
  }

  // 一级与滑架之间重新分配 ±1 kg；末端额外变化 ±0.6 kg；电池移架 ±70 mm。
  private static ChassisSpec alternate(double h, double shift, double tip, double dz) {
    var spec = SubzeroModel.assemble(DRIVE, h, Math.PI, 0);
    var root = spec.structure();
    var stage = root.children().getFirst();
    var carriage = stage.children().getFirst();
    var tool = carriage.children().getFirst();
    var newTool =
        withMass(
            tool,
            Inertia.box(1.7, new Vector3(.03, 0, -.26), .07, .08, .52)
                .plus(Inertia.box(2.1 + tip, new Vector3(.15, 0, -.5334), .235, .12, .10)));
    var newCarriage =
        withMass(
            carriage,
            Inertia.box(3.2 + shift, carriage.inertia().center(), .115, .34, .135),
            newTool);
    var newStage =
        withMass(
            stage, Inertia.box(4 - shift, stage.inertia().center(), .08, .39, .89), newCarriage);
    // 电池只沿 Z 移动。先绕原固定组质心增加平行轴差，再平移到新的合成质心。
    var fixed = root.inertia();
    var center = fixed.center();
    double deltaZ = 6.3 * dz / fixed.mass();
    double deltaI = 6.3 * dz * (2 * (.17 - center.z()) + dz - deltaZ);
    var adjusted =
        new Inertia(
            fixed.mass(),
            center.plus(new Vector3(0, 0, deltaZ)),
            fixed.xx() + deltaI,
            fixed.yy() + deltaI,
            fixed.zz(),
            fixed.xy(),
            fixed.xz() - 6.3 * dz * (-.19 - center.x()),
            fixed.yz());
    return DRIVE.assemble(
        spec.bumper(),
        spec.guards(),
        withMass(root, adjusted, newStage, root.children().getLast()));
  }

  @ParameterizedTest
  @CsvSource({
    "-1,0,0",
    "1,0,0",
    "0,-.6,0",
    "0,.6,0",
    "0,0,-.07",
    "0,0,.07",
    "-1,-.6,-.07",
    "1,.6,.07"
  })
  void uncertainMassDoesNotReverseTheTrend(double shift, double tip, double dz) {
    var low = alternate(.2, shift, tip, dz);
    var high = alternate(1.397, shift, tip, dz);
    double rise = high.underbody().centerHeight() - low.underbody().centerHeight();
    assertEquals(MASS + tip, high.massKg(), 1e-6);
    assertEquals((9 + .5 * shift + tip) * 1.197 / (MASS + tip), rise, .0001);
    var a = brake(low, .001, 3.2);
    var b = brake(high, .001, 3.2);
    System.out.printf(
        "sensitivity %.1f %.1f %.2f dz %.5f transfer %.2f -> %.2f min %.2f -> %.2f%n",
        shift, tip, dz, rise, a.mean, b.mean, a.min, b.min);
    assertTrue(b.mean > a.mean && b.min < a.min);
    assertFalse(a.lifted || b.lifted);
  }

  @Test
  void lowCarriageCannotOverlapTheRaisedIntake() {
    try (var world = new MujocoWorld(.001)) {
      world.car("collision", SubzeroModel.assemble(DRIVE, .75, 0, 0), ORIGIN);
      var error = assertThrows(IllegalStateException.class, world::start);
      assertTrue(
          error.getMessage().contains("arm_near") && error.getMessage().contains("intake_roller"),
          error::getMessage);
    }
  }
}
