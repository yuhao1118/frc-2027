// 核对工程查询结果、学生选择和 Wrapper 参数之间的对应关系。
// 所有断言停在进程创建之前，实车下载只检查命令和环境。
package launcher;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.HashMap;
import java.util.List;
import java.util.Map;
import launcher.Gradle.Project;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

class GradleTest {
  private final Map<String, String> data = new HashMap<>();

  GradleTest() {
    data.put("worlds", "practice,2026,2025");
    data.put("world", "2025");
    data.put("teams", "6766,12429");
    data.put("team", "12429");
    data.put("target", "systemcore");
    data.put("debug", "false");
  }

  private static void assertCommand(Gradle task, String args) {
    String wrapper = "./gradlew";
    if (System.getProperty("os.name").startsWith("Windows")) {
      wrapper = "cmd.exe /d /c gradlew.bat";
    }
    String expected = wrapper + " --console=plain " + args;
    var builder = task.processBuilder();
    assertEquals(List.of(expected.split(" ")), builder.command());
    assertEquals(expected, task.command());
    assertTrue(builder.redirectErrorStream());
    assertFalse(builder.environment().containsKey("AKIT_LOG_PATH"));
    assertFalse(builder.environment().containsKey("HALSIM_EXTENSIONS"));
  }

  @Test
  void readsEffectiveChoicesAndKeepsOtherTasksIndependent() {
    assertCommand(Gradle.query(), "-I launcher/query/options.gradle :launcherInfo");
    data.put("override.frc.sim.pose", "5,4,90");
    data.put("override.wheelWearMm", "2");
    var project = Project.read(data);
    assertEquals("2025", project.world());
    assertEquals("12429", project.team());
    assertEquals(Map.of("frc.sim.pose", "5,4,90", "wheelWearMm", "2"), project.overrides());
    assertCommand(Gradle.deploy(project, "6766", "2026"), ":deploy -PteamNumber=6766 -Pworld=2026");
    assertCommand(Gradle.compile(false), ":compileJava");
    assertCommand(Gradle.compile(true), "build");
    data.remove("debug");
    assertThrows(IllegalArgumentException.class, () -> Project.read(data));
  }

  @ParameterizedTest
  @CsvSource({"world,2099", "worlds,'2025,2026 & :deploy'", "teams,'12429,6766|:deploy'"})
  void rejectsInvalidProjectOptions(String key, String value) {
    data.put(key, value);
    assertThrows(IllegalArgumentException.class, () -> Project.read(data));
  }

  @ParameterizedTest
  @CsvSource({"target,''", "target,other", "team,9999", "debug,true", "debug,unknown"})
  void blocksDeploymentEvenWhenAValidTeamIsReselected(String key, String value) {
    data.put(key, value);
    var project = Project.read(data);
    assertFalse(project.canDeploy());
    assertThrows(IllegalArgumentException.class, () -> Gradle.deploy(project, "6766", "2025"));
  }

  @ParameterizedTest
  @ValueSource(strings = {"gui", "ds"})
  void manualInputsShareDefaultsAndExplicitOverrides(String input) {
    var project = Project.read(data);
    var pose = List.of("8.5", "7.15", "-15");
    var options = new HashMap<String, String>();
    options.put("wheelGrip", "0.8");
    options.put("wheelWearMm", "5");
    options.put("frameClearanceMm", "44.45");
    options.put("battery", "wpilib");
    options.put("frc.sim.vision.streams", "false");
    options.put("frc.sim.seed", "-42");
    String base = "--no-daemon :run -PsimInput=" + input + " -Pworld=practice";
    assertCommand(
        Gradle.simulate(project, input, "practice", pose, options),
        base
            + " -Dfrc.sim.pose=8.5,7.15,-15 -PwheelGrip=0.8 -PwheelWearMm=5"
            + " -PframeClearanceMm=44.45 -Pbattery=wpilib -Dfrc.sim.vision.streams=false"
            + " -Dfrc.sim.seed=-42");
    assertCommand(Gradle.simulate(project, input, "practice", List.of(), Map.of()), base);
  }

  @ParameterizedTest
  @ValueSource(strings = {"0", "-9223372036854775808", "9223372036854775807"})
  void annualFieldDropsOnlyFrameHeightAndPreservesLongSeed(String seed) {
    var options = new HashMap<String, String>();
    options.put("wheelGrip", "1");
    options.put("wheelWearMm", "0");
    options.put("frameClearanceMm", "100");
    options.put("battery", "agm");
    options.put("frc.sim.vision.streams", "true");
    options.put("frc.sim.seed", seed);
    assertCommand(
        Gradle.simulate(Project.read(data), "ds", "2025", List.of(), options),
        "--no-daemon :run -PsimInput=ds -Pworld=2025 -PwheelGrip=1 -PwheelWearMm=0"
            + " -Pbattery=agm -Dfrc.sim.vision.streams=true -Dfrc.sim.seed="
            + seed);
  }

  @ParameterizedTest
  @CsvSource({
    "wheelGrip,0",
    "wheelGrip,1.1",
    "wheelWearMm,-1",
    "wheelWearMm,6",
    "frameClearanceMm,0",
    "battery,agm & :deploy",
    "frc.sim.vision.streams,yes",
    "frc.sim.seed,9223372036854775808",
    "frc.sim.seed,-9223372036854775809",
    "frc.sim.seed,1.5"
  })
  void rejectsInvalidAdvancedValue(String key, String value) {
    var options = Map.of(key, value);
    assertThrows(
        IllegalArgumentException.class,
        () -> Gradle.simulate(Project.read(data), "gui", "practice", List.of(), options));
  }

  @Test
  void rejectsInheritedConflictsAndInsufficientClearance() {
    for (var key :
        List.of(
            "scenario",
            "condition",
            "loadTiming",
            "externalRunConfiguration",
            "frameClearanceMm")) {
      data.put("override." + key, "1");
      var project = Project.read(data);
      assertThrows(
          IllegalArgumentException.class,
          () -> Gradle.simulate(project, "gui", "2025", List.of(), Map.of()),
          key);
      data.remove("override." + key);
    }
    data.put("override.wheelWearMm", "2");
    for (var height : List.of("1", "2")) {
      var options = Map.of("frameClearanceMm", height);
      assertThrows(
          IllegalArgumentException.class,
          () -> Gradle.simulate(Project.read(data), "ds", "practice", List.of(), options));
    }
  }

  @Test
  void rejectsIncompletePoseAndUnexpectedCommandArguments() {
    var project = Project.read(data);
    for (var pose :
        List.of(
            List.of("1", "2"),
            List.of("", "2", "0"),
            List.of("NaN", "2", "0"),
            List.of("1", "Infinity", "0"),
            List.of("1", "2", "0 & :deploy"))) {
      assertThrows(
          IllegalArgumentException.class,
          () -> Gradle.simulate(project, "gui", "2025", pose, Map.of()));
    }
    assertThrows(
        IllegalArgumentException.class,
        () -> Gradle.simulate(project, "gui :deploy", "2025", List.of(), Map.of()));
    assertThrows(
        IllegalArgumentException.class, () -> Gradle.deploy(project, "6766 & echo", "2025"));
    assertThrows(IllegalArgumentException.class, () -> Gradle.deploy(project, "6766", "2024"));
  }
}
