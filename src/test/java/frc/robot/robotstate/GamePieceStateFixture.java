// 跨子 JVM 的 SIM/REPLAY fixture 入口：record 写源日志，replay 从源日志恢复并写回放日志。
// 与 GamePieceStateTest 共享 Source、输入键、场景与生产 renderer。
package frc.robot.robotstate;

import frc.robot.robotstate.GamePieceState.Source;
import frc.robot.robotstate.PoseState.Snapshot;
import java.util.List;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.Timer;

/**
 * 共享 main 入口：record 阶段在本进程启动 Logger 写源日志；replay 阶段从源日志恢复输入并写回放日志。
 *
 * <p>两阶段都在独立子 JVM 运行，避免污染 JUnit worker 的静态 Logger。参数：&lt;record|replay&gt; &lt;simLogPath&gt;
 * &lt;replayLogPath&gt;（replay 阶段需要 replayLogPath）。
 */
public final class GamePieceStateFixture {

  static final int FIXTURE_CYCLES = 300;
  static final String FIXTURE_INPUT_KEY = "Fixture/PieceInputs";

  private GamePieceStateFixture() {}

  public static void main(String[] args) throws Exception {
    String mode = args[0];
    String simLogPath = args[1];

    HAL.initialize();

    // 刷新 HAL 的 DS 缓存，初始化系统状态采样。
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    HAL.simPeriodicBefore();
    Logger.AdvancedHooks.disableRobotBaseCheck();
    Logger.disableConsoleCapture();

    if (mode.equals("record")) {
      runRecord(simLogPath);
    } else {
      String replayLogPath = args[2];
      runReplay(simLogPath, replayLogPath);
    }
  }

  private static void runRecord(String simLogPath) {
    Logger.addDataReceiver(
        new WPILOGWriter(simLogPath)
            .withNoCompression()
            .withAdvantageScopeOpenBehavior(WPILOGWriter.AdvantageScopeOpenBehavior.NEVER));
    Logger.start();

    var inputs = new FixtureInputs();
    var poseState = new PoseState(Timer::getTimestamp);
    var state = new GamePieceState(poseState, createSources(inputs));

    runCycles(inputs, poseState, state, true);
  }

  private static void runReplay(String simLogPath, String replayLogPath) {
    Logger.setReplaySource(new WPILOGReader(simLogPath));
    Logger.addDataReceiver(
        new WPILOGWriter(replayLogPath)
            .withNoCompression()
            .withAdvantageScopeOpenBehavior(WPILOGWriter.AdvantageScopeOpenBehavior.NEVER));
    Logger.start();

    var inputs = new FixtureInputs();
    var poseState = new PoseState(Timer::getTimestamp);
    var state = new GamePieceState(poseState, createSources(inputs));

    runCycles(inputs, poseState, state, false);
  }

  /** 每周期推进回放源、设置/恢复输入、production update、afterUser 写出；record 末尾额外写一尾帧保证最后周期落盘。 */
  private static void runCycles(
      FixtureInputs inputs, PoseState poseState, GamePieceState state, boolean sim) {
    for (int i = 0; i < FIXTURE_CYCLES; i++) {
      if (i > 0) {
        Logger.AdvancedHooks.invokePeriodicBeforeUser();
      }

      if (sim) {
        setScenario(inputs, i);
      }

      Logger.processInputs(FIXTURE_INPUT_KEY, inputs);

      // 与生产一致：先有本周期的位姿，再更新道具状态。
      poseState.accept(poseSnapshot(robotPose(inputs)));
      state.update();
      Logger.recordOutput("Fixture/RobotPose", new Pose3d(robotPose(inputs)));
      Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);

      if (sim) {
        Timer.delay(0.02);
      }
    }

    if (sim) {
      Logger.AdvancedHooks.invokePeriodicBeforeUser();
      Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
    }

    Logger.end();
  }

  // ── 共享装配与场景 ──

  /** 装配 coral（随电梯+臂）、algae（固定）、fuel 两来源（同 key，间距 0.25m）。 */
  static List<Source> createSources(FixtureInputs inputs) {
    return List.of(
        new Source("coral", () -> coralAnchor(inputs), () -> inputs.coralPieces),
        new Source(
            "algae",
            () -> new Pose3d(new Translation3d(0.3, 0.3, 0.4), new Rotation3d()),
            () -> inputs.algaePieces),
        new Source(
            "fuel",
            () -> new Pose3d(new Translation3d(0.3, -0.30, 0.3), new Rotation3d()),
            () -> inputs.fuelSourceAPieces),
        new Source(
            "fuel",
            () -> new Pose3d(new Translation3d(0.3, -0.55, 0.3), new Rotation3d()),
            () -> inputs.fuelSourceBPieces));
  }

  // 把场景里的机器人位姿发布成一份位姿状态快照。
  static Snapshot poseSnapshot(Pose2d pose) {
    return new Snapshot(
        pose, new ChassisVelocities(), 0, true, true, pose, PoseState.Quality.VISION);
  }

  static Pose2d robotPose(FixtureInputs inputs) {
    return new Pose2d(inputs.robotX, inputs.robotY, new Rotation2d(inputs.robotYawRadians));
  }

  private static Pose3d coralAnchor(FixtureInputs inputs) {
    double x = -0.18 + 0.0889;
    double z = 0.10 + 0.22225 + inputs.elevatorHeightMeters;
    return new Pose3d(new Translation3d(x, 0, z), new Rotation3d(0, inputs.armAngleRadians, 0));
  }

  /** 按阶段设置机器人位姿、机构状态与道具局部快照（出现/持有/释放）。 */
  static void setScenario(FixtureInputs inputs, int cycle) {
    int phase = cycle / 50;

    switch (phase) {
      case 0 -> {
        inputs.robotX = 0;
        inputs.robotY = 0;
        inputs.robotYawRadians = 0;
        inputs.elevatorHeightMeters = 0.0;
        inputs.armAngleRadians = 0;

        inputs.coralPieces = new Pose3d[0];
        inputs.algaePieces = new Pose3d[0];
        inputs.fuelSourceAPieces = new Pose3d[0];
        inputs.fuelSourceBPieces = new Pose3d[0];
      }
      case 1 -> {
        inputs.robotX = 2;
        inputs.robotY = 1;
        inputs.robotYawRadians = Math.PI / 2;
        inputs.elevatorHeightMeters = 0.5;
        inputs.armAngleRadians = Math.toRadians(15);

        inputs.coralPieces =
            new Pose3d[] {new Pose3d(new Translation3d(0.1, 0, 0), new Rotation3d())};
        inputs.algaePieces = new Pose3d[0];
        inputs.fuelSourceAPieces = new Pose3d[0];
        inputs.fuelSourceBPieces = new Pose3d[0];
      }
      case 2 -> {
        inputs.robotX = 3;
        inputs.robotY = 2;
        inputs.robotYawRadians = Math.toRadians(45);
        inputs.elevatorHeightMeters = 0.8;
        inputs.armAngleRadians = Math.toRadians(30);

        inputs.coralPieces =
            new Pose3d[] {new Pose3d(new Translation3d(0.1, 0, 0), new Rotation3d())};
        inputs.algaePieces =
            new Pose3d[] {new Pose3d(new Translation3d(0, 0.1, 0), new Rotation3d())};
        inputs.fuelSourceAPieces = new Pose3d[0];
        inputs.fuelSourceBPieces = new Pose3d[0];
      }
      case 3 -> {
        inputs.robotX = 4;
        inputs.robotY = 0;
        inputs.robotYawRadians = Math.PI;
        inputs.elevatorHeightMeters = 1.0;
        inputs.armAngleRadians = Math.toRadians(45);

        inputs.coralPieces = new Pose3d[0];
        inputs.algaePieces =
            new Pose3d[] {new Pose3d(new Translation3d(0, 0.1, 0), new Rotation3d())};
        inputs.fuelSourceAPieces =
            new Pose3d[] {new Pose3d(new Translation3d(0.05, 0, 0), new Rotation3d())};
        inputs.fuelSourceBPieces = new Pose3d[0];
      }
      case 4 -> {
        inputs.robotX = 2;
        inputs.robotY = 3;
        inputs.robotYawRadians = Math.PI / 2;
        inputs.elevatorHeightMeters = 0.6;
        inputs.armAngleRadians = Math.toRadians(20);

        inputs.coralPieces = new Pose3d[0];
        inputs.algaePieces = new Pose3d[0];
        inputs.fuelSourceAPieces =
            new Pose3d[] {new Pose3d(new Translation3d(0.05, 0, 0), new Rotation3d())};
        inputs.fuelSourceBPieces =
            new Pose3d[] {
              new Pose3d(new Translation3d(0, 0, 0), new Rotation3d()),
              new Pose3d(new Translation3d(0.25, 0, 0), new Rotation3d())
            };
      }
      default -> {
        inputs.robotX = 0;
        inputs.robotY = 0;
        inputs.robotYawRadians = 0;
        inputs.elevatorHeightMeters = 0.2;
        inputs.armAngleRadians = Math.toRadians(5);

        inputs.coralPieces = new Pose3d[0];
        inputs.algaePieces = new Pose3d[0];
        inputs.fuelSourceAPieces = new Pose3d[0];
        inputs.fuelSourceBPieces = new Pose3d[0];
      }
    }
  }

  /** 受控 fixture 输入：机器人位姿、机构状态、各 source 局部道具快照。 */
  static final class FixtureInputs implements LoggableInputs {
    public double robotX;
    public double robotY;
    public double robotYawRadians;
    public double elevatorHeightMeters;
    public double armAngleRadians;
    public Pose3d[] coralPieces = new Pose3d[0];
    public Pose3d[] algaePieces = new Pose3d[0];
    public Pose3d[] fuelSourceAPieces = new Pose3d[0];
    public Pose3d[] fuelSourceBPieces = new Pose3d[0];

    @Override
    public void toLog(LogTable table) {
      table.put("RobotX", robotX);
      table.put("RobotY", robotY);
      table.put("RobotYawRadians", robotYawRadians);
      table.put("ElevatorHeightMeters", elevatorHeightMeters);
      table.put("ArmAngleRadians", armAngleRadians);
      table.put("CoralPieces", Pose3d.struct, coralPieces);
      table.put("AlgaePieces", Pose3d.struct, algaePieces);
      table.put("FuelSourceAPieces", Pose3d.struct, fuelSourceAPieces);
      table.put("FuelSourceBPieces", Pose3d.struct, fuelSourceBPieces);
    }

    @Override
    public void fromLog(LogTable table) {
      robotX = table.get("RobotX", robotX);
      robotY = table.get("RobotY", robotY);
      robotYawRadians = table.get("RobotYawRadians", robotYawRadians);
      elevatorHeightMeters = table.get("ElevatorHeightMeters", elevatorHeightMeters);
      armAngleRadians = table.get("ArmAngleRadians", armAngleRadians);
      coralPieces = table.get("CoralPieces", Pose3d.struct, new Pose3d[0]);
      algaePieces = table.get("AlgaePieces", Pose3d.struct, new Pose3d[0]);
      fuelSourceAPieces = table.get("FuelSourceAPieces", Pose3d.struct, new Pose3d[0]);
      fuelSourceBPieces = table.get("FuelSourceBPieces", Pose3d.struct, new Pose3d[0]);
    }
  }
}
