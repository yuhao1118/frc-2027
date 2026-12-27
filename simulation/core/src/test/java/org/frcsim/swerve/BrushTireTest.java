// 复核 195 的滑动刚度、低速过渡、摩擦圆和回正力矩。
// 直接对照力和冲量，未借用车上控制器或估计器作判据。
package org.frcsim.swerve;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;

class BrushTireTest {
  private final BrushTire tire = new BrushTire(8000, 6000, .01, .012);

  @Tag("world")
  @Test
  void longitudinalAndLateralForcesShareTheSameContact() {
    assertEquals(-96, tire.force(120, .012, 0).rolling(), 1e-12);

    var side = tire.force(120, 0, .012);

    assertEquals(-72, side.lateral(), 1e-12);
    assertEquals(.012 * 72 * .4, side.aligning(), 1e-12);

    var both = tire.force(120, .02, .02);

    assertEquals(-96, both.rolling(), 1e-12);
    assertEquals(-72, both.lateral(), 1e-12);
    assertEquals(0, both.aligning(), 1e-12);
  }

  @Test
  void zeroLoadHasNoTractionAndCreepIsContinuous() {
    assertEquals(BrushTire.Force.NONE, tire.force(0, 1, 1));
    assertEquals(BrushTire.Force.NONE, tire.force(120, 0, 0));
    assertEquals(20, tire.force(120, -.005, 0).rolling(), 1e-12);
    assertEquals(-80, tire.force(120, .01, 0).rolling(), 1e-12);
    assertEquals(-80, tire.force(120, .01 - 1e-12, 0).rolling(), 1e-7);
  }

  @Test
  void aSingleStepCannotPushThroughRest() {
    var force = tire.atContact(120, .012, -.01, 2, 50, .001);

    assertEquals(-24, force.rolling(), 1e-10);
    assertEquals(15, force.lateral(), 1e-10);
    assertEquals(tire.force(120, 1, -1), tire.atContact(120, 1, -1, 2, 50, .001));
  }
}
