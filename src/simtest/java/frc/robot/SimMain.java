// 独立 JVM 中的桌面入口。只给生产 Robot 加仿真输入和只读的日志观察者。
// 正常退出前先禁用并断开，进程退出原因另存，供 JUnit 与源日志交叉核实。
package frc.robot;

import combata.world.WorldOptions;
import frc.robot.subsystems.drive.DriveConfig;
import frc.robot.support.SimSession;
import java.io.IOException;
import java.net.BindException;
import java.net.InetSocketAddress;
import java.net.NetworkInterface;
import java.net.ServerSocket;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import org.littletonrobotics.junction.Logger;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.HAL;
import sim.SimDriver2027;

public final class SimMain {
  public static void main(String[] args) throws IOException {
    var scenario = SimScenario.named(args[0]);
    var options = WorldOptions.read(scenario.exercise());

    System.setProperty("frc.sim.exercise", scenario.exercise().name());
    Path path = checkEnvironment();

    // RobotBase 捕获构造异常后仍以 0 退出。显式试验参数须在进入框架前向 Gradle 报错。
    if (System.getProperty("frc.sim.driveOutput") != null
        || System.getProperty("frc.sim.steerOutput") != null) {
      DriveConfig.simulation().checkOutputs(Constants.Mode.SIM);
    }

    Files.writeString(
        path.resolveSibling("run.txt"), "effective=" + options + "\n", StandardOpenOption.APPEND);
    RobotBase.startRobot(() -> startRobot(scenario, path));
  }

  private static Path checkEnvironment() throws IOException {
    if (System.getenv("AKIT_LOG_PATH") != null
        || !System.getenv().getOrDefault("HALSIM_EXTENSIONS", "").isBlank()) {
      throw new IllegalStateException("场景禁止使用回放或外部扩展");
    }

    // macOS 上通配地址可能漏掉已占用的回环地址。分别检查，不向已有服务发数据。
    checkPort(new InetSocketAddress(5810));
    checkPort(new InetSocketAddress("127.0.0.1", 5810));
    var ipv6 = new InetSocketAddress("::1", 5810);

    if (!Boolean.getBoolean("java.net.preferIPv4Stack")
        && NetworkInterface.getByInetAddress(ipv6.getAddress()) != null) {
      checkPort(ipv6);
    }

    System.out.println("NT 5810 空闲，SIM pid=" + ProcessHandle.current().pid());
    var path = Path.of(System.getProperty("frc.log"));

    if (!path.isAbsolute() || Files.exists(path)) {
      throw new IllegalArgumentException("期望全新日志 " + path);
    }

    return path;
  }

  private static void checkPort(InetSocketAddress address) throws IOException {
    try (var probe = new ServerSocket()) {
      probe.setReuseAddress(false);
      probe.bind(address);
    } catch (BindException busy) {
      throw new IllegalStateException("NT 5810 无法绑定 " + address + "，请核对端口和进程所属工作区后重试", busy);
    }
  }

  private static Robot startRobot(SimScenario scenario, Path path) {
    if (Constants.MODE != Constants.Mode.SIM) {
      throw new IllegalStateException("仅限桌面 SIM");
    }

    var session = new SimSession(new SimDriver2027());
    Runtime.getRuntime().addShutdownHook(new Thread(() -> closeSession(session, path)));
    Logger.addDataReceiver(session);
    var robot = new Robot();
    scenario.actions().accept(session, robot.container().poseState());
    session.stopAfterSteps();
    HAL.registerSimPeriodicAfterCallback(
        () -> {
          session.tick();

          // LoggedOpModeRobot 的原生等待不会因 Java interrupt 可靠退出。仅结束这个隔离进程。
          if (session.finished()) {
            System.exit(0);
          }
        });

    return robot;
  }

  private static void closeSession(SimSession session, Path path) {
    try {
      if (!session.finished()) {
        session.cancel();
      }

      if (session.finished()) {
        Logger.end();
      }

      Files.writeString(path.resolveSibling("session.txt"), session.outcome() + "\n");
    } catch (IOException | InterruptedException e) {
      e.printStackTrace();
    }
  }
}
