// 根据本工程的有效选项生成受限的 Wrapper 参数，预览和执行使用同一份列表。
// 每次任务持有自己的进程与输出。只有手动仿真允许请求停止。
package launcher;

import java.io.IOException;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.TimeUnit;

final class Gradle {
  enum Task {
    QUERY,
    COMPILE,
    BUILD,
    SIM,
    DEPLOY
  }

  record Project(
      List<String> worlds,
      String world,
      List<String> teams,
      String team,
      boolean canDeploy,
      Map<String, String> overrides) {
    static Project read(Map<String, String> values) {
      if (!values
          .keySet()
          .containsAll(List.of("worlds", "world", "teams", "team", "target", "debug"))) {
        throw new IllegalArgumentException("工程选项不完整，按 R 重新读取");
      }
      var worlds = List.of(values.get("worlds").split(","));
      var teams = List.of(values.get("teams").split(","));
      var world = values.get("world");
      var team = values.get("team");
      if (!worlds.contains(world)
          || worlds.stream().anyMatch(w -> !w.matches("practice|[0-9]{4}"))
          || teams.stream().anyMatch(t -> !t.matches("[0-9]+"))) {
        throw new IllegalArgumentException("工程返回了无效场地或队号，请检查地图和项目设置");
      }
      var overrides = new HashMap<String, String>();
      values.forEach(
          (key, value) -> {
            if (key.startsWith("override.")) {
              overrides.put(key.substring("override.".length()), value);
            }
          });
      boolean available =
          teams.contains(team)
              && values.get("target").equals("systemcore")
              && values.get("debug").equals("false");
      return new Project(worlds, world, teams, team, available, Map.copyOf(overrides));
    }

    void checkWorld(String id) {
      if (!worlds.contains(id)) {
        throw new IllegalArgumentException("找不到所选场地，请按 R 重新读取");
      }
    }
  }

  private static final boolean WINDOWS = System.getProperty("os.name").startsWith("Windows");
  private final List<String> arguments;
  final Task task;

  private Gradle(Task task, String... args) {
    this.task = task;
    var command = new ArrayList<String>();
    if (WINDOWS) {
      command.addAll(List.of("cmd.exe", "/d", "/c", "gradlew.bat"));
    } else {
      command.add("./gradlew");
    }
    command.add("--console=plain");
    command.addAll(List.of(args));
    arguments = List.copyOf(command);
  }

  static Gradle query() {
    return new Gradle(Task.QUERY, "-I", "launcher/query/options.gradle", ":launcherInfo");
  }

  static Gradle compile(boolean full) {
    if (full) {
      return new Gradle(Task.BUILD, "build");
    }
    return new Gradle(Task.COMPILE, ":compileJava");
  }

  static Gradle deploy(Project project, String team, String world) {
    project.checkWorld(world);
    if (!project.canDeploy() || !project.teams().contains(team)) {
      throw new IllegalArgumentException("请核对目标、队号和 debugMode，按 R 重新读取");
    }
    return new Gradle(Task.DEPLOY, ":deploy", "-PteamNumber=" + team, "-Pworld=" + world);
  }

  static Gradle simulate(
      Project project,
      String input,
      String world,
      List<String> pose,
      Map<String, String> overrides) {
    project.checkWorld(world);
    if (!List.of("gui", "ds").contains(input)) {
      throw new IllegalArgumentException("请选择驾驶方式");
    }
    for (var key : List.of("scenario", "condition", "loadTiming", "externalRunConfiguration")) {
      if (project.overrides().containsKey(key)) {
        throw new IllegalArgumentException("手动驾驶前请清除工程属性 " + key);
      }
    }
    var flags =
        new ArrayList<>(List.of("--no-daemon", ":run", "-PsimInput=" + input, "-Pworld=" + world));
    if (!pose.isEmpty()) {
      if (pose.size() != 3) {
        throw new IllegalArgumentException("请填写 X、Y、朝向");
      }
      for (var value : pose) {
        number("X、Y 和朝向", value);
      }
      flags.add("-Dfrc.sim.pose=" + String.join(",", pose));
    }
    if (overrides.containsKey("wheelGrip")) {
      double grip = number("抓地倍率", overrides.get("wheelGrip"));
      if (grip <= 0 || grip > 1) {
        throw new IllegalArgumentException("抓地倍率应大于 0 且不超过 1");
      }
      flags.add("-PwheelGrip=" + overrides.get("wheelGrip"));
    }
    if (overrides.containsKey("wheelWearMm")) {
      double wear = number("轮胎磨损", overrides.get("wheelWearMm"));
      if (wear < 0 || wear > 5) {
        throw new IllegalArgumentException("轮胎磨损应在 0 到 5 mm 之间");
      }
      flags.add("-PwheelWearMm=" + overrides.get("wheelWearMm"));
    }
    if (world.equals("practice") && overrides.containsKey("frameClearanceMm")) {
      double clearance = number("新轮梁高", overrides.get("frameClearanceMm"));
      String wear = overrides.getOrDefault("wheelWearMm", project.overrides().get("wheelWearMm"));
      if (clearance <= 0 || (wear != null && clearance <= number("轮胎磨损", wear))) {
        throw new IllegalArgumentException("新轮梁高必须大于轮胎磨损量");
      }
      flags.add("-PframeClearanceMm=" + overrides.get("frameClearanceMm"));
    } else if (!world.equals("practice") && project.overrides().containsKey("frameClearanceMm")) {
      throw new IllegalArgumentException("请先清除工程属性 frameClearanceMm，年度场地不支持梁高");
    }
    if (overrides.containsKey("battery")) {
      String model = overrides.get("battery");
      if (!List.of("agm", "wpilib").contains(model)) {
        throw new IllegalArgumentException("请选择电池模型");
      }
      flags.add("-Pbattery=" + model);
    }
    if (overrides.containsKey("frc.sim.vision.streams")) {
      String streams = overrides.get("frc.sim.vision.streams");
      if (!List.of("true", "false").contains(streams)) {
        throw new IllegalArgumentException("请选择相机视频流开关");
      }
      flags.add("-Dfrc.sim.vision.streams=" + streams);
    }
    if (overrides.containsKey("frc.sim.seed")) {
      try {
        flags.add("-Dfrc.sim.seed=" + Long.parseLong(overrides.get("frc.sim.seed")));
      } catch (NumberFormatException invalid) {
        throw new IllegalArgumentException("随机种子应为 64 位有符号整数");
      }
    }
    return new Gradle(Task.SIM, flags.toArray(String[]::new));
  }

  private static double number(String label, String value) {
    if (!value.matches("[+-]?(?:[0-9]+\\.?[0-9]*|\\.[0-9]+)")
        || !Double.isFinite(Double.parseDouble(value))) {
      throw new IllegalArgumentException(label + "需要填写有限数值");
    }
    return Double.parseDouble(value);
  }

  String command() {
    return String.join(" ", arguments);
  }

  ProcessBuilder processBuilder() {
    var builder = new ProcessBuilder(arguments).redirectErrorStream(true);
    builder.environment().remove("AKIT_LOG_PATH");
    builder.environment().remove("HALSIM_EXTENSIONS");
    return builder;
  }

  // 仅读本任务输出。控制字符不会进入终端，首错另存，长输出保留有界的末尾。
  final Map<String, String> metadata = new HashMap<>();
  private final ArrayDeque<String> lines = new ArrayDeque<>();
  private String firstError = "";
  private boolean explainNext;
  private int dropped;
  private volatile Process process;
  private volatile List<ProcessHandle> children = List.of();
  volatile long outputVersion;
  private volatile boolean stopping;
  private volatile boolean finished;
  private volatile boolean ready;
  private long startTime;
  String result = "";
  boolean success;

  synchronized List<String> output() {
    var copy = new ArrayList<String>();
    copy.add("$ " + command());
    if (dropped > 0) {
      copy.add("… 已省略前 " + dropped + " 行");
      if (!firstError.isBlank()) {
        copy.add(firstError);
      }
    }
    copy.addAll(lines);
    return copy;
  }

  private synchronized void append(String line) {
    line = line.replace("\t", "    ").replaceAll("\\p{Cc}", "");
    if (line.length() > 4096) {
      line = line.substring(0, 4096) + " … 已截断";
    }
    if (task == Task.QUERY && line.startsWith("launcher.") && line.contains("=")) {
      int split = line.indexOf('=');
      metadata.put(line.substring(9, split), line.substring(split + 1));
    }
    if (firstError.isBlank()
        && !line.isBlank()
        && (explainNext
            || line.contains(": error:")
            || line.contains(": 错误:")
            || line.contains("Exception in thread")
            || line.startsWith("ERROR:"))) {
      firstError = line.strip();
    }
    explainNext = line.contains("What went wrong:");
    if (line.contains("Robot program startup complete")) {
      ready = true;
    }
    if (lines.size() >= 1500) {
      lines.removeFirst();
      dropped++;
    }
    lines.add(line);
    outputVersion++;
  }

  boolean busy() {
    return startTime != 0 && !finished;
  }

  String status() {
    if (!busy()) {
      return result;
    }
    String title =
        switch (task) {
          case QUERY -> "正在准备工程，首次下载和编译可能需要几分钟";
          case SIM -> "正在启动仿真";
          case DEPLOY -> "正在下载，请勿关闭终端";
          case COMPILE -> "正在编译";
          case BUILD -> "正在构建与测试";
        };
    if (ready) {
      title = "仿真中";
    }
    if (stopping) {
      title = "正在停止仿真";
    }
    return title + "  " + TimeUnit.NANOSECONDS.toSeconds(System.nanoTime() - startTime) + "s";
  }

  void start() {
    startTime = System.nanoTime();
    Thread.startVirtualThread(this::execute);
  }

  private void execute() {
    try {
      if (task == Task.SIM && !portAvailable()) {
        result = "5810 端口被占用，请先关闭已有的仿真";
        return;
      }
      synchronized (this) {
        if (stopping) {
          result = "已取消启动";
          return;
        }
        process = processBuilder().start();
      }
      process.getOutputStream().close();
      try (var input = process.inputReader()) {
        input.lines().forEach(this::append);
      }
      int code = process.waitFor();
      if (task == Task.SIM) {
        awaitRelease();
        if (!portAvailable()) {
          result = "5810 仍被占用，请核对仿真是否退出";
          return;
        }
      }
      if (stopping) {
        result = "已停止仿真";
      } else if (code == 0) {
        success = true;
        result =
            switch (task) {
              case QUERY -> "";
              case SIM -> "仿真已退出";
              case DEPLOY -> "下载完成，请核对驾驶站";
              case COMPILE -> "编译通过";
              case BUILD -> "构建通过";
            };
      } else {
        result = "失败 (" + code + ")  " + firstError + "  按 L 查看输出";
      }
    } catch (IOException | RuntimeException error) {
      result = "启动或读取失败  " + error.getMessage();
      append(result);
    } catch (InterruptedException interrupted) {
      Thread.currentThread().interrupt();
      result = "任务中断，请核对进程状态";
    } finally {
      finished = true;
    }
  }

  private static boolean portAvailable() {
    try (var server = new ServerSocket()) {
      // macOS 允许通配地址与只绑定回环的监听者复用端口。检查时必须独占。
      server.setReuseAddress(false);
      server.bind(new InetSocketAddress(5810));
      return true;
    } catch (IOException busy) {
      return false;
    }
  }

  synchronized void stopSimulation() {
    if (task == Task.SIM && busy() && !stopping) {
      stopping = true;
      if (process != null) {
        cancelClient();
      }
    }
  }

  // 断开本次 Wrapper 客户端，让单次 Gradle Daemon 自行取消 JavaExec。
  private void cancelClient() {
    children = process.descendants().toList();
    if (WINDOWS) {
      // gradlew.bat 由 cmd /d 启动，直接子进程是 java -jar gradle-wrapper.jar。
      process
          .children()
          .filter(h -> h.info().command().orElse("").toLowerCase().endsWith("\\java.exe"))
          .forEach(ProcessHandle::destroy);
    }
    process.toHandle().destroy();
  }

  private void awaitRelease() throws InterruptedException {
    if (!stopping) {
      return;
    }
    for (int i = 0;
        i < 100 && (!portAvailable() || children.stream().anyMatch(ProcessHandle::isAlive));
        i++) {
      Thread.sleep(100);
    }
    if (children.stream().anyMatch(ProcessHandle::isAlive)) {
      throw new IllegalStateException("仍有子进程未退出，请核对后重试");
    }
  }
}
