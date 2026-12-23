// 验证 GamePieceState 的坐标变换、分组、空语义、读取接口与 SIM/REPLAY 一致性。
// 单元测试直接观察 production computeFieldPieces 和 getPieces 输出；fixture 跨子进程用官方 Logger 验证日志输出。
package frc.robot.robotstate;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.robotstate.GamePieceState.Source;
import frc.robot.subsystems.drive.DriveStateSnapshot;
import frc.robot.superstructure.GameContext.HeldPiece;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Supplier;
import org.junit.jupiter.api.Test;
import org.wpilib.datalog.DataLogReader;
import org.wpilib.datalog.DataLogRecord;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * 单元测试覆盖坐标变换、yaw、机构 pitch+道具旋转、空数组清残影、同 key 多来源、多类型、出现保持释放，以及 update 之后的读取。 fixture 测试在独立子 JVM 跑
 * SIM 记录与 REPLAY 恢复，用官方 DataLogReader 读取真实日志输出，按 GamePieces 各组逐条断言时间戳与原始字节一致。
 */
class GamePieceStateTest {

  // ── 单元测试：直接观察 production computeFieldPieces 输出 ──

  // 用给定的机器人位姿建一份道具状态：位姿状态先发布这个位姿，道具状态从它读取。
  private static GamePieceState stateAt(List<Source> sources, Pose2d robotPose) {
    var poseState = new PoseState(() -> 0);
    poseState.accept(
        new DriveStateSnapshot(
            robotPose,
            new ChassisVelocities(),
            0,
            true,
            true,
            robotPose,
            DriveStateSnapshot.Quality.VISION));
    return new GamePieceState(poseState, sources);
  }

  @Test
  void translationAtOrigin() {
    var source =
        coralSource(
            () -> new Pose3d(new Translation3d(0.3, 0, 0.5), new Rotation3d()),
            () -> new Pose3d[] {new Pose3d(new Translation3d(0.1, 0, 0), new Rotation3d())});
    var state = stateAt(List.of(source), new Pose2d());
    var result = state.computeFieldPieces();
    assertEquals(1, result.get("coral").size());
    var piece = result.get("coral").get(0);
    assertEquals(0.4, piece.getX(), 1e-9);
    assertEquals(0.0, piece.getY(), 1e-9);
    assertEquals(0.5, piece.getZ(), 1e-9);
  }

  @Test
  void robotYawAppliedOnce() {
    var source =
        coralSource(
            () -> new Pose3d(new Translation3d(0.3, 0, 0.5), new Rotation3d()),
            () -> new Pose3d[] {new Pose3d(new Translation3d(0.1, 0, 0), new Rotation3d())});
    var state = stateAt(List.of(source), new Pose2d(2, 1, new Rotation2d(Math.PI / 2)));
    var result = state.computeFieldPieces();
    var piece = result.get("coral").get(0);
    // rot90° × (0.4, 0, 0.5) = (0, 0.4, 0.5)；field (2,1,0)+(0,0.4,0.5)=(2,1.4,0.5)。
    assertEquals(2.0, piece.getX(), 1e-9);
    assertEquals(1.4, piece.getY(), 1e-9);
    assertEquals(0.5, piece.getZ(), 1e-9);
    assertEquals(Math.PI / 2, piece.getRotation().getZ(), 1e-9);
  }

  @Test
  void mechanismPitchAndPieceRotation() {
    // anchor pitch 45°（绕 Y）、localPiece yaw 90°（绕 Z）。
    var anchor = new Pose3d(new Translation3d(0.3, 0, 1.0), new Rotation3d(0, Math.PI / 4, 0));
    var piece = new Pose3d(new Translation3d(0.1, 0, 0), new Rotation3d(0, 0, Math.PI / 2));
    var source = coralSource(() -> anchor, () -> new Pose3d[] {piece});
    var state = stateAt(List.of(source), new Pose2d());
    var result = state.computeFieldPieces().get("coral").get(0);
    // anchor pitch 45° 把 localPiece (0.1,0,0) 转到 (0.1cos45, 0, -0.1sin45)。
    double s = Math.sin(Math.PI / 4);
    double c = Math.cos(Math.PI / 4);
    assertEquals(0.3 + 0.1 * c, result.getX(), 1e-9);
    assertEquals(0.0, result.getY(), 1e-9);
    assertEquals(1.0 - 0.1 * s, result.getZ(), 1e-9);
    // 朝向：R_y(45)×R_z(90) 作用到 (1,0,0) → R_z(90) 得 (0,1,0)，再 R_y(45) 仍为 (0,1,0)。
    var worldX = new Translation3d(1, 0, 0).rotateBy(result.getRotation());
    assertEquals(0.0, worldX.getX(), 1e-9);
    assertEquals(1.0, worldX.getY(), 1e-9);
    assertEquals(0.0, worldX.getZ(), 1e-9);
    // 朝向：R_y(45)×R_z(90) 作用到 (0,1,0) → R_z(90) 得 (-1,0,0)，再 R_y(45) 得 (-cos45,0,sin45)。
    var worldY = new Translation3d(0, 1, 0).rotateBy(result.getRotation());
    assertEquals(-c, worldY.getX(), 1e-9);
    assertEquals(0.0, worldY.getY(), 1e-9);
    assertEquals(s, worldY.getZ(), 1e-9);
  }

  @Test
  void emptyArrayClearsResidual() {
    var source =
        coralSource(
            () -> new Pose3d(new Translation3d(0.3, 0, 0.5), new Rotation3d()),
            () -> new Pose3d[0]);
    var state = stateAt(List.of(source), new Pose2d());
    var result = state.computeFieldPieces();
    assertTrue(result.containsKey("coral"));
    assertEquals(0, result.get("coral").size());
  }

  @Test
  void sameKeyTwoSourcesConcatenate() {
    var sourceA =
        coralSource(
            () -> new Pose3d(new Translation3d(0.3, 0, 0.5), new Rotation3d()),
            () -> new Pose3d[] {new Pose3d(new Translation3d(0.1, 0, 0), new Rotation3d())});
    var sourceB =
        coralSource(
            () -> new Pose3d(new Translation3d(-0.3, 0, 0.5), new Rotation3d()),
            () -> new Pose3d[] {new Pose3d(new Translation3d(-0.1, 0, 0), new Rotation3d())});
    var state = stateAt(List.of(sourceA, sourceB), new Pose2d());
    var result = state.computeFieldPieces();
    assertEquals(2, result.get("coral").size());
  }

  @Test
  void multipleKeysSeparate() {
    var coral =
        coralSource(
            () -> new Pose3d(new Translation3d(0.3, 0, 0.5), new Rotation3d()),
            () -> new Pose3d[] {new Pose3d(new Translation3d(0.1, 0, 0), new Rotation3d())});
    var algae =
        new Source(
            "algae",
            () -> new Pose3d(new Translation3d(0.3, 0.3, 0.4), new Rotation3d()),
            () -> new Pose3d[] {new Pose3d(new Translation3d(0, 0.1, 0), new Rotation3d())});
    var state = stateAt(List.of(coral, algae), new Pose2d());
    var result = state.computeFieldPieces();
    assertEquals(1, result.get("coral").size());
    assertEquals(1, result.get("algae").size());
  }

  @Test
  void appearHoldRelease() {
    var held = new int[] {0};
    var source =
        coralSource(
            () -> new Pose3d(new Translation3d(0.3, 0, 0.5), new Rotation3d()),
            () -> {
              if (held[0] == 1) {
                return new Pose3d[] {new Pose3d(new Translation3d(0.1, 0, 0), new Rotation3d())};
              }
              return new Pose3d[0];
            });
    var state = stateAt(List.of(source), new Pose2d());

    assertEquals(0, state.computeFieldPieces().get("coral").size());
    held[0] = 1;
    assertEquals(1, state.computeFieldPieces().get("coral").size());
    held[0] = 0;
    assertEquals(0, state.computeFieldPieces().get("coral").size());
  }

  @Test
  void noSourceProducesNoOutput() {
    var state = stateAt(List.of(), new Pose2d());
    var result = state.computeFieldPieces();
    assertTrue(result.isEmpty());
  }

  @Test
  void updateStoresPiecesForEachKey() {
    var coral =
        coralSource(
            () -> new Pose3d(new Translation3d(0.3, 0, 0.5), new Rotation3d()),
            () -> new Pose3d[] {new Pose3d(new Translation3d(0.1, 0, 0), new Rotation3d())});
    var algae = new Source("algae", () -> new Pose3d(), () -> new Pose3d[0]);
    var state = stateAt(List.of(coral, algae), new Pose2d(2, 1, new Rotation2d(Math.PI / 2)));

    // 更新之前没有任何道具。
    assertTrue(state.getPieces("coral").isEmpty());
    state.update();
    var piece = state.getPieces("coral").get(0);
    assertEquals(2.0, piece.getX(), 1e-9);
    assertEquals(1.4, piece.getY(), 1e-9);
    // 已注册的 key 没有道具时是空列表；没有注册的 key 也是空列表。
    assertTrue(state.getPieces("algae").isEmpty());
    assertTrue(state.getPieces("fuel").isEmpty());
  }

  // ── fixture 测试：子进程 SIM 记录 + 子进程 REPLAY 恢复，官方 DataLogReader 读日志逐变更比较 ──

  @Test
  void simReplayConsistency() throws Exception {
    Path fixtureDir = Path.of(".trae/game-piece-state").toAbsolutePath();
    Files.createDirectories(fixtureDir);
    Path simLog = fixtureDir.resolve("sim.wpilog");
    Path replayLog = fixtureDir.resolve("replay.wpilog");
    Path simStdout = fixtureDir.resolve("sim_stdout.txt");
    Path simStderr = fixtureDir.resolve("sim_stderr.txt");
    Path replayStdout = fixtureDir.resolve("replay_stdout.txt");
    Path replayStderr = fixtureDir.resolve("replay_stderr.txt");

    String classpath = System.getProperty("java.class.path");
    String javaBin = Path.of(System.getProperty("java.home"), "bin", "java").toString();
    String libPath = System.getProperty("java.library.path");

    List<String> recordCmd = baseCommand(javaBin, classpath, libPath, "record", simLog.toString());
    List<String> replayCmd =
        baseCommand(javaBin, classpath, libPath, "replay", simLog.toString(), replayLog.toString());

    runSubprocess(recordCmd, simStdout, simStderr, "SIM");
    runSubprocess(replayCmd, replayStdout, replayStderr, "REPLAY");

    // JUnit 用官方 DataLogReader 读两份日志；子 JVM 回放仍用 AKit WPILOGReader，生产链路不变。
    GamePieceLog simLog2 = readGamePieceChanges(simLog, "RealOutputs");
    GamePieceLog replayLog2 = readGamePieceChanges(replayLog, "ReplayOutputs");

    List<String> keys = List.of("coral", "algae", "fuel");
    int poseSize = Pose3d.struct.getSize();
    assertEquals(56, poseSize, "Pose3d struct 大小应为 56");

    boolean hasEmpty = false;
    boolean hasNonEmpty = false;
    boolean fuelHas3 = false;

    for (String key : keys) {
      assertEquals("struct:Pose3d[]", simLog2.types.get(key), "SIM key=" + key + " 类型不准确");
      assertEquals("struct:Pose3d[]", replayLog2.types.get(key), "REPLAY key=" + key + " 类型不准确");
      var simList = simLog2.changes.get(key);
      var replayList = replayLog2.changes.get(key);
      assertNotNull(simList, "SIM 缺少 key=" + key);
      assertNotNull(replayList, "REPLAY 缺少 key=" + key);
      assertFalse(simList.isEmpty(), "SIM key=" + key + " 无变更记录");
      assertFalse(replayList.isEmpty(), "REPLAY key=" + key + " 无变更记录");
      assertEquals(simList.size(), replayList.size(), key + " 变更记录数不匹配");
      for (int i = 0; i < simList.size(); i++) {
        var simRec = simList.get(i);
        var replayRec = replayList.get(i);
        assertEquals(simRec.getTimestamp(), replayRec.getTimestamp(), key + " 第" + i + "条时间戳不匹配");
        assertArrayEquals(simRec.getRaw(), replayRec.getRaw(), key + " 第" + i + "条原始字节不匹配");
      }
      for (var rec : simList) {
        int len = rec.getRaw().length;
        if (len == 0) {
          hasEmpty = true;
        } else {
          hasNonEmpty = true;
          if (key.equals("fuel") && len == 3 * poseSize) {
            fuelHas3 = true;
          }
        }
      }
    }
    assertTrue(hasEmpty, "源日志未出现空数组");
    assertTrue(hasNonEmpty, "源日志未出现非空数组");
    assertTrue(fuelHas3, "Fuel 未出现 3 件（" + 3 * poseSize + " 字节）记录");
  }

  // ── fixture 测试辅助 ──

  private static List<String> baseCommand(
      String javaBin, String classpath, String libPath, String mode, String... fixtureArgs) {
    List<String> cmd = new ArrayList<>();
    cmd.add(javaBin);
    cmd.add("-cp");
    cmd.add(classpath);
    cmd.add("-Djava.library.path=" + libPath);
    cmd.add("frc.robot.robotstate.GamePieceStateFixture");
    cmd.add(mode);
    for (String a : fixtureArgs) {
      cmd.add(a);
    }
    return cmd;
  }

  private static void runSubprocess(
      List<String> cmd, Path stdoutFile, Path stderrFile, String label) throws Exception {
    ProcessBuilder pb = new ProcessBuilder(cmd);
    pb.redirectOutput(stdoutFile.toFile());
    pb.redirectError(stderrFile.toFile());
    Process process = pb.start();
    boolean finished = process.waitFor(90, TimeUnit.SECONDS);
    if (!finished) {
      process.destroyForcibly();
      String stderr = Files.exists(stderrFile) ? Files.readString(stderrFile) : "(no stderr)";
      fail(label + " 子进程 90s 未结束，已终止；stderr:\n" + stderr);
    }
    int exitCode = process.exitValue();
    if (exitCode != 0) {
      String stdout = Files.exists(stdoutFile) ? Files.readString(stdoutFile) : "(no stdout)";
      String stderr = Files.exists(stderrFile) ? Files.readString(stderrFile) : "(no stderr)";
      fail(label + " 子进程退出码 " + exitCode + "；stdout:\n" + stdout + "\nstderr:\n" + stderr);
    }
  }

  /** 官方 DataLogReader 读取日志，按 start 建立 entry→name/type 映射，只提取 GamePieces/<key> 的数据变更。 */
  private static GamePieceLog readGamePieceChanges(Path logPath, String outputPrefix)
      throws IOException {
    DataLogReader reader = new DataLogReader(logPath.toString());
    assertTrue(reader.isValid(), "日志无效: " + logPath);
    Map<Integer, String> entryToName = new HashMap<>();
    GamePieceLog out = new GamePieceLog();
    String prefix = "/" + outputPrefix + "/RobotState/GamePieces/";
    for (DataLogRecord record : reader) {
      if (record.isStart()) {
        var data = record.getStartData();
        entryToName.put(data.entry, data.name);
        if (data.name.startsWith(prefix)) {
          String key = data.name.substring(prefix.length());
          out.types.put(key, data.type);
        }
      } else if (!record.isControl()) {
        String name = entryToName.get(record.getEntry());
        if (name == null || !name.startsWith(prefix)) {
          continue;
        }
        String key = name.substring(prefix.length());
        out.changes.computeIfAbsent(key, k -> new ArrayList<>()).add(record);
      }
    }
    return out;
  }

  private static Source coralSource(Supplier<Pose3d> anchor, Supplier<Pose3d[]> pieces) {
    return new Source("coral", anchor, pieces);
  }

  /** GamePieces 日志解析结果：各 key 的 struct 类型与数据变更记录列表。 */
  private static final class GamePieceLog {
    final Map<String, String> types = new LinkedHashMap<>();
    final Map<String, List<DataLogRecord>> changes = new LinkedHashMap<>();
  }

  @Test
  void handoffMovesOnePieceBetweenAnchorsAndReleaseClearsIt() {
    var components = new RobotComponentState(() -> .85);
    components.update();
    var held = new AtomicReference<>(HeldPiece.CORAL_INTAKE);
    var state = stateAt(components.pieces(held::get), new Pose2d(3, 1, Rotation2d.fromDegrees(90)));
    state.update();
    var intake = state.getPieces("Coral").getFirst();
    assertEquals(3, intake.getX(), .002);
    assertEquals(1.24131, intake.getY(), .002);
    assertEquals(.4171, intake.getZ(), .002);
    held.set(HeldPiece.CORAL_ARM);
    state.update();
    assertEquals(1, state.getPieces("Coral").size());
    var arm = state.getPieces("Coral").getFirst();
    assertEquals(1.24131, arm.getY(), .002);
    assertEquals(1.60565, arm.getZ(), .002);
    held.set(HeldPiece.ALGAE_ARM);
    state.update();
    assertTrue(state.getPieces("Coral").isEmpty());
    assertEquals(List.of(arm), state.getPieces("Algae"));
    held.set(HeldPiece.NONE);
    state.update();
    assertTrue(state.getPieces("Algae").isEmpty());
  }
}
