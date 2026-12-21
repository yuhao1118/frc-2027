// 桌面入口显式交给 Robot 的装配选项。生产构建只有接入点，不依赖物理库。
// 装配前校验运行模式，物理状态不会传给控制层。
package frc.robot;

import frc.robot.subsystems.drive.DriveAssembly;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.subsystems.elevator.ElevatorIOSim;
import frc.robot.subsystems.power.PowerIO;
import frc.robot.subsystems.vision.photon.VisionIOPhotonVisionSim;
import frc.robot.subsystems.vision.photon.VisionIOPhotonVisionSim.Factory;
import java.util.Map;
import org.wpilib.fields.Field;

public interface Simulation {
  record Supply(PowerIO distribution, ElevatorIOSim.Loads elevator) {}

  /** 在各机构 IO 启动前设置母线，关闭各 IO 后由配电恢复。 */
  Supply supply();

  default Factory photonCameras() {
    return VisionIOPhotonVisionSim.STANDARD;
  }

  String layoutId();

  Map<String, String> metadata();

  DriveAssembly.Setup drive(DriveConfig config, Field field);
}
