// 在独立的 2026 桌面项目用 -ea 运行，示范从 XboxController 读回一组输入。
// 只与 common 和 2026 适配一起编译，不依赖 6766 的程序。
package sim;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController;
import sim.SimDriver.Mode;
import sim.SimDriver.Pad;
import sim.SimDriver.Station;

public class DriveExample {
  public static void main(String[] args) {
    if (!DriveExample.class.desiredAssertionStatus()) throw new IllegalStateException("请加 -ea");
    if (!HAL.initialize(500, 0)) throw new IllegalStateException();
    SimDriver ds = new SimDriver2026();
    var pad = new XboxController(0);
    ds.select(Station.BLUE, Mode.TELEOP, "");
    ds.pad(0, Pad.CENTER);
    ds.send(false);
    assert DriverStation.isDSAttached() && !DriverStation.isEnabled();
    ds.pad(0, new Pad(true, 0.25, -0.5, 0.75, true, true, false));
    ds.send(true);
    assert DriverStation.isTeleopEnabled() && pad.isConnected();
    assert pad.getLeftX() == 0.25
        && pad.getLeftY() == -0.5
        && pad.getRightX() == 0.75
        && pad.getBButton()
        && pad.getPOV() == 0;
    ds.pad(0, new Pad(true, 0, 0, 0, false, false, true));
    ds.send(true);
    assert !pad.getBButton() && pad.getPOV() == 180;
    ds.pad(0, Pad.CENTER);
    ds.send(true);
    assert pad.getPOV() == -1 && pad.getLeftY() == 0;
    ds.pad(0, Pad.UNPLUGGED);
    ds.send(false);
    assert !pad.isConnected() && !DriverStation.isEnabled();
    ds.detach();
    DriverStation.refreshData();
    assert !DriverStation.isDSAttached();
    System.out.println("2026.2.1 Xbox HID input passed");
    HAL.shutdown();
  }
}
