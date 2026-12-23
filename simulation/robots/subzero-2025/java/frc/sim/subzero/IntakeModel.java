// 翻转总成只保留一个活动轴。锁止底轴的固定质量归车架，两个辊的质量随侧板运动。
// 轴速和堵转单独由设备适配计算，不再给辊分配第二份刚体质量。
package frc.sim.subzero;

import java.util.List;
import org.frcsim.physics.BodySpec;
import org.frcsim.physics.BodySpec.Inertia;
import org.frcsim.physics.BodySpec.Shape;
import org.frcsim.physics.JointSpec;
import org.frcsim.physics.JointSpec.Axis;
import org.frcsim.physics.JointSpec.Kind;
import org.frcsim.physics.Vector3;

public final class IntakeModel {
  public static final String PIVOT = "intake_pivot";
  public static final double REDUCTION = 75.7202;
  public static final double ROLLER_INERTIA = .000103 + .002;

  private IntakeModel() {}

  static BodySpec intake(double radians) {
    var mass = Inertia.box(4, new Vector3(-.055, 0, .155), .21, .54, .26);
    var joint =
        new JointSpec(
            Kind.HINGE,
            Axis.Y,
            0,
            Math.toRadians(126),
            radians,
            .000103 * REDUCTION * REDUCTION,
            .18,
            "");
    return new BodySpec(
        PIVOT,
        new Vector3(.3302, 0, .17145),
        joint,
        mass,
        List.of(
            Shape.roller(
                "intake_roller", new Vector3(-.16321358, 0, .25552039), .0508, .7239, List.of()),
            Shape.roller(
                "center_roller", new Vector3(-.01455935, 0, .23578457), .0508, .7239, List.of()),
            new Shape(
                "intake_left",
                new Vector3(-.033, .3651, .116),
                new Vector3(.07, .0064, .236),
                List.of()),
            new Shape(
                "intake_right",
                new Vector3(-.033, -.3651, .116),
                new Vector3(.07, .0064, .236),
                List.of())),
        List.of());
  }
}
