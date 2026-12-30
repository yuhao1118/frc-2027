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
    data.put("overrides", "");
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
    data.put("overrides", "frc.sim.pose,wheelWearMm");
    var project = Project.read(data);
    assertEquals("2025", project.world());
    assertEquals("12429", project.team());
    assertEquals(List.of("frc.sim.pose", "wheelWearMm"), project.overrides());
    assertCommand(Gradle.deploy(project, "6766", "2026"), ":deploy -PteamNumber=6766 -Pworld=2026");
    assertCommand(Gradle.compile(), ":compileJava");
    assertCommand(Gradle.build(), "build");
    data.remove("debug");
    assertThrows(IllegalArgumentException.class, () -> Project.read(data));
  }

  @ParameterizedTest
  @CsvSource({
    "world,2099",
    "worlds,'2025,2026 & :deploy'",
    "teams,'12429,6766|:deploy'",
    "teams,'12429,'"
  })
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
    var pose = List.of("-0.241", "-3.1285", "165");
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
            + " -Dfrc.sim.pose=-0.241,-3.1285,165 -PwheelGrip=0.8 -PwheelWearMm=5"
            + " -PframeClearanceMm=44.45 -Pbattery=wpilib -Dfrc.sim.vision.streams=false"
            + " -Dfrc.sim.seed=-42");
    assertCommand(Gradle.simulate(project, input, "practice", List.of(), Map.of()), base);
  }

  @ParameterizedTest
  @ValueSource(strings = {"0", "-9223372036854775808", "9223372036854775807"})
  void annualFieldDropsOnlyFrameHeightAndPreservesLongSeed(String seed) {
    var options = Map.of("frameClearanceMm", "100", "battery", "agm", "frc.sim.seed", seed);
    assertCommand(
        Gradle.simulate(Project.read(data), "ds", "2025", List.of(), options),
        "--no-daemon :run -PsimInput=ds -Pworld=2025 -Pbattery=agm -Dfrc.sim.seed=" + seed);
  }

  @Test
  void leavesPhysicalLimitsToWorldOptions() {
    var options = Map.of("wheelGrip", "1.1", "wheelWearMm", "6", "frameClearanceMm", "2");
    assertCommand(
        Gradle.simulate(Project.read(data), "gui", "practice", List.of(), options),
        "--no-daemon :run -PsimInput=gui -Pworld=practice"
            + " -PwheelGrip=1.1 -PwheelWearMm=6 -PframeClearanceMm=2");
  }

  @ParameterizedTest
  @CsvSource({
    "wheelGrip,NaN",
    "wheelWearMm,1&echo",
    "frameClearanceMm,1.2.3",
    "battery,agm & :deploy",
    "frc.sim.vision.streams,yes",
    "frc.sim.seed,9223372036854775808",
    "frc.sim.seed,1.5"
  })
  void rejectsInvalidAdvancedFormat(String key, String value) {
    var project = Project.read(data);
    assertThrows(
        IllegalArgumentException.class,
        () -> Gradle.simulate(project, "gui", "practice", List.of(), Map.of(key, value)));
  }

  @ParameterizedTest
  @CsvSource({
    "scenario",
    "condition",
    "loadTiming",
    "externalRunConfiguration",
    "frameClearanceMm"
  })
  void rejectsInheritedConflicts(String key) {
    data.put("overrides", key);
    var project = Project.read(data);
    assertThrows(
        IllegalArgumentException.class,
        () -> Gradle.simulate(project, "gui", "2025", List.of(), Map.of()));
  }

  @Test
  void rejectsIncompletePoseAndUnexpectedCommandArguments() {
    var project = Project.read(data);
    for (var pose :
        List.of(
            List.of("1", "2"),
            List.of("", "2", "0"),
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
