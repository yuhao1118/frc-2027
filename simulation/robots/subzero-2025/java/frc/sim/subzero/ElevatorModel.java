// 两段嵌套滑轨等行程，滑架绝对高度为两段相对行程之和。
// 把两台电机的卷筒扭矩按虚功换到主动轴，回写时只看实际行程。
package frc.sim.subzero;

import java.util.List;
import org.frcsim.physics.BodySpec;
import org.frcsim.physics.BodySpec.Inertia;
import org.frcsim.physics.BodySpec.Shape;
import org.frcsim.physics.JointSpec;
import org.frcsim.physics.JointSpec.Axis;
import org.frcsim.physics.JointSpec.Kind;
import org.frcsim.physics.Vector3;

public final class ElevatorModel {
  public static final String STAGE = "elevator_stage";
  public static final String CARRIAGE = "elevator_carriage";
  public static final double REDUCTION = 4;
  public static final double SPOOL_RADIUS = .01905;
  public static final double TRAVEL = 1.397;
  private static final double ROTOR_INERTIA = .000103;

  private ElevatorModel() {}

  public static double stageForce(double drumNm) {
    return 2 * drumNm / SPOOL_RADIUS;
  }

  public static double drumAngle(double height) {
    return height / SPOOL_RADIUS;
  }

  static Inertia frame() {
    return Inertia.box(8, new Vector3(-.056, 0, .54), .12, .49, .95);
  }

  static List<Shape> rails() {
    return List.of(
        new Shape(
            "mast_left", new Vector3(-.056, .235, .54), new Vector3(.05, .038, .95), List.of()),
        new Shape(
            "mast_right", new Vector3(-.056, -.235, .54), new Vector3(.05, .038, .95), List.of()),
        new Shape(
            "lower_crossbar", new Vector3(.10, 0, .126), new Vector3(.15, .44, .044), List.of()));
  }

  static BodySpec lift(double h, Inertia carriage, List<BodySpec> tools) {
    double ratio = 2 * REDUCTION / SPOOL_RADIUS;
    var follower = new JointSpec(Kind.SLIDE, Axis.Z, 0, TRAVEL / 2, h / 2, 0, 3, STAGE);
    var slide =
        new BodySpec(
            CARRIAGE,
            Vector3.ZERO,
            follower,
            carriage,
            List.of(
                new Shape(
                    "carriage_plate",
                    new Vector3(.025, 0, .22225),
                    new Vector3(.045, .31, .09),
                    List.of())),
            tools);
    var leader =
        new JointSpec(
            Kind.SLIDE, Axis.Z, 0, TRAVEL / 2, h / 2, 2 * ROTOR_INERTIA * ratio * ratio, 6, "");
    return new BodySpec(
        STAGE,
        Vector3.ZERO,
        leader,
        Inertia.box(4, new Vector3(0, 0, .542), .08, .39, .89),
        List.of(
            new Shape(
                "stage_left", new Vector3(0, .19, .542), new Vector3(.04, .032, .89), List.of()),
            new Shape(
                "stage_right", new Vector3(0, -.19, .542), new Vector3(.04, .032, .89), List.of())),
        List.of(slide));
  }

  static Inertia carriage() {
    return Inertia.box(3.2, new Vector3(.025, 0, .22225), .115, .34, .135);
  }
}
