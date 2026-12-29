// 训练车保留 6766 轮位与车底梁板。外廓只用于摆车，四根护垫分别参与接触。
// 固定质量不含轮轴、舵轴、滑轨和翻转件。盒子的尺寸用于估算质量分布。
package subzero;

import java.util.List;
import org.frcsim.physics.BodySpec;
import org.frcsim.physics.BodySpec.Inertia;
import org.frcsim.physics.Vector3;
import org.frcsim.swerve.ChassisSpec;
import org.frcsim.swerve.ChassisSpec.Part;

final class ChassisModel {
  private ChassisModel() {}

  static ChassisSpec assemble(ChassisSpec drive, List<BodySpec> mechanisms) {
    var skin = drive.bumper();
    double length = skin.length(), width = skin.width(), depth = .075;
    // 两侧各用一整块平面承受侧撞。端部接缝留在前后面，避免平行撞击重复生成共面约束。
    var guards =
        List.of(
            new Part(
                "front",
                (length - depth) / 2,
                0,
                depth,
                width - 2 * depth,
                skin.bottom(),
                skin.thickness()),
            new Part(
                "rear",
                -(length - depth) / 2,
                0,
                depth,
                width - 2 * depth,
                skin.bottom(),
                skin.thickness()),
            new Part(
                "left", 0, (width - depth) / 2, length, depth, skin.bottom(), skin.thickness()),
            new Part(
                "right", 0, -(width - depth) / 2, length, depth, skin.bottom(), skin.thickness()));

    var fixed =
        Inertia.box(6.3, new Vector3(0, 0, .12), .74, .74, .07)
            .plus(Inertia.box(6.3, new Vector3(-.19, 0, .17), .17, .26, .18))
            .plus(Inertia.box(5.1, new Vector3(-.08, 0, .14), .52, .54, .10))
            .plus(Inertia.box(5.6, new Vector3(0, 0, .21), .64, .64, .34))
            .plus(ElevatorModel.frame());
    for (var w : drive.wheels()) {
      fixed = fixed.plus(Inertia.box(2.6, new Vector3(w.x(), w.y(), .114), .15, .15, .17));
    }
    for (var pad : guards) {
      fixed =
          fixed.plus(
              Inertia.box(
                  1.4,
                  new Vector3(pad.x(), pad.y(), pad.bottom() + pad.thickness() / 2),
                  pad.length(),
                  pad.width(),
                  pad.thickness()));
    }
    return drive.assemble(skin, guards, BodySpec.base(fixed, ElevatorModel.rails(), mechanisms));
  }
}
