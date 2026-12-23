// 以向下为零，正角朝机器人右侧。杆件与末端分别估重后合并为一个转动刚体。
// ±350° 是训练用的软件行程包络，线束和机械止挡尚未实测。
package frc.sim.subzero;

import java.util.List;
import org.frcsim.physics.BodySpec;
import org.frcsim.physics.BodySpec.Inertia;
import org.frcsim.physics.BodySpec.Shape;
import org.frcsim.physics.JointSpec;
import org.frcsim.physics.JointSpec.Axis;
import org.frcsim.physics.JointSpec.Kind;
import org.frcsim.physics.Vector3;

public final class ArmModel {
  public static final String PIVOT = "arm_pivot";
  public static final double REDUCTION = 67.5;
  public static final double ROLLER_INERTIA = .000103 + .0001;
  public static final double ENCODER_RATIO = 2.2222;

  public static double encoderTurns(double radians) {
    return radians / (2 * Math.PI * ENCODER_RATIO) + .7209;
  }

  private ArmModel() {}

  static BodySpec arm(double radians) {
    var rod = new Vector3(.03, 0, -.26);
    var end = new Vector3(.15, 0, -.5334);
    var mass = Inertia.box(1.7, rod, .07, .08, .52).plus(Inertia.box(2.1, end, .235, .12, .10));
    var joint =
        new JointSpec(
            Kind.HINGE,
            Axis.NEGATIVE_X,
            Math.toRadians(-350),
            Math.toRadians(350),
            radians,
            .000103 * REDUCTION * REDUCTION,
            .16,
            "");
    return new BodySpec(
        PIVOT,
        new Vector3(.0889, 0, .22225),
        joint,
        mass,
        List.of(
            new Shape("arm_beam", rod, new Vector3(.052, .048, .52), List.of("lower_crossbar")),
            Shape.roller(
                "arm_near",
                new Vector3(.0597035382, 0, -.5334),
                .0762,
                .1016,
                List.of("lower_crossbar", "intake_roller", "center_roller")),
            Shape.roller(
                "arm_far",
                new Vector3(.2451235382, 0, -.5334),
                .0762,
                .1016,
                List.of("lower_crossbar", "intake_roller", "center_roller"))),
        List.of());
  }
}
