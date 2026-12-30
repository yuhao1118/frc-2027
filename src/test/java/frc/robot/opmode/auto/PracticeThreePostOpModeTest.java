// 独立核对十六个实物点和每条条件边，尤其检查同址回访。
// 用同拍的位姿和车体速度驱动原生绑定，排除只看距离或只看朝向的误判。
package frc.robot.opmode.auto;

import static org.junit.jupiter.api.Assertions.*;

import com.pathplanner.lib.commandsv3.AutoBindings;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath.ConditionTransition;
import com.pathplanner.lib.path.PathPlannerPath.DistanceTransition;
import frc.robot.field.FieldDefinition;
import frc.robot.robotstate.PoseState;
import frc.robot.robotstate.PoseState.Quality;
import frc.robot.robotstate.PoseState.Snapshot;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

class PracticeThreePostOpModeTest {
  private final PoseState state = new PoseState(() -> 0);

  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void eachVisitHasItsOwnConditionAndOneOrdinaryGuide() {
    var bindings = new AutoBindings();
    var limits = new PathConstraints(4, 10, 12);
    var path = PracticeThreePostOpMode.course(FieldDefinition.PRACTICE, state, bindings, limits);
    var visitLimits = new PathConstraints(1.30, 10, 12);
    bindings.validateConditions(path.conditionNames());
    double[] x = {
      7.179, 6.259, 5.259, 4.259, 3.259, 4.259, 5.259, 6.259, 7.179, 6.259, 5.259, 4.259, 3.259,
      2.259, 1.339, 2.259
    };
    double[] y = {
      -.9785, -1.9785, -.9785, .0215, -.9785, -1.9785, -.9785, .0215, -.9785, -1.9785, -.9785,
      .0215, -.9785, -1.9785, -.9785, .0215
    };
    int[] heading = {-90, 180, 90, 180, -90, 0, 90, 0, -90, 180, 90, 180, -90, 180, 90, 0};
    assertEquals(15, path.conditionNames().size());
    var node = path.root();
    for (int i = 0; i < 16; i++) {
      var mark = new Pose2d(x[i], y[i], Rotation2d.fromDegrees(heading[i]));
      assertEquals(visitLimits, node.waypoint().constraints());
      assertEquals(mark.getTranslation(), node.waypoint().position());
      assertEquals(mark.getRotation(), node.waypoint().rotation());
      if (i == 15) {
        assertTrue(path.outgoing(node.id()).isEmpty());
        break;
      }
      var edge = path.outgoing(node.id()).getFirst();
      var condition = assertInstanceOf(ConditionTransition.class, edge.transition()).name();
      sample(mark, -.3);
      assertFalse(bindings.condition(condition));
      sample(mark, 0);
      assertFalse(bindings.condition(condition));
      sample(
          new Pose2d(mark.getTranslation(), mark.getRotation().plus(Rotation2d.fromDegrees(2))), 1);
      assertFalse(bindings.condition(condition));
      sample(new Pose2d(x[i] + .11, y[i], mark.getRotation()), 1);
      assertFalse(bindings.condition(condition));
      sample(mark, 1);
      assertTrue(bindings.condition(condition));
      var guide = path.node(edge.targetId());
      assertEquals(limits, guide.waypoint().constraints());
      var guideExit = path.outgoing(guide.id()).getFirst();
      assertEquals(new DistanceTransition(.20), guideExit.transition());
      node = path.node(guideExit.targetId());
    }
  }

  @Test
  void travelDirectionIsIndependentOfTheNose() {
    var target = new Pose2d(1, 2, Rotation2d.fromDegrees(37));
    sample(target, 1);
    assertTrue(PracticeThreePostOpMode.crossed(state, target, Rotation2d.ZERO));
    assertFalse(PracticeThreePostOpMode.crossed(state, target, Rotation2d.PI));
  }

  private void sample(Pose2d pose, double forward) {
    var speed = new ChassisVelocities(forward, 0, 0);
    state.accept(new Snapshot(pose, speed, 0, true, true, pose, Quality.VISION));
  }
}
