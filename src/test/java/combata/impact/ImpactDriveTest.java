// 用 50 kg 标准车核对碰撞试验车的轮轴限幅和供电。
// 另一台停放的车不接收驱动请求，停用时保留惯性。
package combata.impact;

import static org.junit.jupiter.api.Assertions.*;

import java.util.List;
import org.frcsim.physics.MujocoWorld;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.power.Battery;
import org.frcsim.swerve.BrushTire;
import org.frcsim.swerve.ChassisSpec;
import org.frcsim.swerve.ChassisSpec.Part;
import org.frcsim.swerve.ChassisSpec.Steering;
import org.frcsim.swerve.ChassisSpec.Underbody;
import org.frcsim.swerve.ChassisSpec.Wheel;
import org.frcsim.swerve.ChassisSpec.WheelDynamics;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

class ImpactDriveTest {
  @Tag("world")
  @Test
  void secondCarOnlyReceivesLimitedWheelTorqueFromItsOwnBattery() {
    double dt = .001;

    try (var arena = new MujocoWorld(dt)) {
      var spec = chassis();
      var movingCar = arena.car("other", spec, new Pose(0, 0, 0));
      var parked = arena.car("parked", spec, new Pose(-2, 0, 0));
      var drive = new ImpactDrive(movingCar, spec, Battery.Spec.agm(.015));

      assertThrows(IllegalArgumentException.class, () -> drive.drive(dt, true, Double.NaN, 0));

      double peak = 0;

      for (int i = 0; i < 2500; i++) {
        var out = drive.drive(dt, true, 6, 8);

        assertEquals(3, out.request().getNorm(), 1e-9);
        assertTrue(out.acceleration() <= 3 + 1e-9);
        assertTrue(Math.abs(out.wheelTorqueNm()) <= 3 * 50 * .05 / 4 + 1e-9);

        peak = Math.max(peak, out.supply().amps());
        arena.step();
        var v = movingCar.state().fieldVelocity();

        assertTrue(Math.hypot(v.vx(), v.vy()) < 3.001);
      }

      var moving = movingCar.state();

      assertEquals(1.8, moving.fieldVelocity().vx(), .05);
      assertEquals(2.4, moving.fieldVelocity().vy(), .05);
      assertTrue(peak > 20);

      var off = drive.drive(dt, false, 10, -3);

      assertEquals(0, off.wheelTorqueNm());
      assertEquals(0, off.acceleration());
      assertEquals(5, off.supply().amps());
      assertTrue(off.supply().charge() < 1);

      arena.step();

      assertTrue(movingCar.state().pose().y() > moving.pose().y());
      assertEquals(-2, parked.state().pose().x(), 1e-9);
    }
  }

  private static ChassisSpec chassis() {
    var wheels =
        List.of(new Wheel(.3, .3), new Wheel(.3, -.3), new Wheel(-.3, .3), new Wheel(-.3, -.3));
    return new ChassisSpec(
        50,
        8,
        new Part("Bumper", 0, 0, .9, .9, .1265, .127),
        .3,
        Underbody.estimate(.20, .05, 8, .9, .9, .2, List.of()),
        new WheelDynamics(.05, .0025, 0, new BrushTire(8000, 6000, .01, .012), 1),
        new Steering(.01, 0),
        wheels);
  }
}
