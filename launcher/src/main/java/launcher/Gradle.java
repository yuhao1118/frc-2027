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
  static final List<String> DRIVERS = List.of("gui", "ds");
  static final List<String> BATTERIES = List.of("", "agm", "wpilib");
  static final List<String> STREAMS = List.of("", "true", "false");

  enum Task {
    QUERY("正在准备工程，首次下载和编译可能需要几分钟", ""),
    COMPILE("正在编译", "编译通过"),
    BUILD("正在构建与测试", "构建通过"),
    SIM("正在启动仿真", "仿真已退出"),
    DEPLOY("正在下载，请勿关闭终端", "下载完成，请核对驾驶站");

    final String running;
    final String completed;

    Task(String running, String completed) {
      this.running = running;
      this.completed = completed;
    }
  }

  record Project(
      List<String> worlds,
      String world,
      List<String> teams,
      String team,
      boolean canDeploy,
      List<String> overrides) {
    static Project read(Map<String, String> values) {
      var required = List.of("worlds", "world", "teams", "team", "target", "debug", "overrides");
      if (!values.keySet().containsAll(required)) {
        throw new IllegalArgumentException("工程选项不完整，按 R 重新读取");
      }
      var worlds = readIds(values.get("worlds"), "practice|[0-9]{4}", "场地");
      var teams = readIds(values.get("teams"), "[0-9]+", "队号");
      var world = values.get("world");
      if (!worlds.contains(world)) {
        throw new IllegalArgumentException("默认场地不在可选范围内，请检查地图和项目设置");
      }

      var team = values.get("team");
      boolean systemCore = values.get("target").equals("systemcore");
      boolean debugOff = values.get("debug").equals("false");
      boolean canDeploy = systemCore && debugOff && teams.contains(team);
      String names = values.get("overrides");
      List<String> overrides = List.of();
      if (!names.isEmpty()) {
        overrides = List.of(names.split(","));
      }
      return new Project(worlds, world, teams, team, canDeploy, overrides);
    }

    private static List<String> readIds(String csv, String format, String label) {
      var ids = List.of(csv.split(",", -1));
      if (ids.stream().anyMatch(id -> !id.matches(format))) {
        throw new IllegalArgumentException("工程返回了无效" + label + "，请检查地图和项目设置");
      }
      return ids;
    }

    void checkManualInput(String selectedWorld, String input) {
      checkWorld(selectedWorld);
      requireChoice("驾驶方式", input, DRIVERS);
      for (var key : List.of("scenario", "condition", "loadTiming", "externalRunConfiguration")) {
        if (overrides.contains(key)) {
          throw new IllegalArgumentException("手动驾驶前请清除工程属性 " + key);
        }
      }
      if (!selectedWorld.equals("practice") && overrides.contains("frameClearanceMm")) {
        throw new IllegalArgumentException("请先清除工程属性 frameClearanceMm，年度场地不支持梁高");
      }
    }

    void checkWorld(String id) {
      if (!worlds.contains(id)) {
        throw new IllegalArgumentException("找不到所选场地，请按 R 重新读取");
      }
    }
  }

  private static final boolean WINDOWS = System.getProperty("os.name").startsWith("Windows");
  final Task task;
  private final List<String> arguments;
  private volatile Process process;
  private volatile List<ProcessHandle> children = List.of();
  private volatile boolean stopping;
  private volatile boolean ready;
  private long startTime;

  private final ArrayDeque<String> lines = new ArrayDeque<>();
  private String firstError = "";
  private boolean explainNext;
  private int dropped;

  // 后台最后写入 finished，终端线程再读取查询结果。
  final Map<String, String> metadata = new HashMap<>();
  private String result = "";
  boolean success;
  volatile boolean finished;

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

  static Gradle compile() {
    return new Gradle(Task.COMPILE, ":compileJava");
  }

  static Gradle build() {
    return new Gradle(Task.BUILD, "build");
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
    project.checkManualInput(world, input);
    var flags =
        new ArrayList<>(List.of("--no-daemon", ":run", "-PsimInput=" + input, "-Pworld=" + world));

    if (!pose.isEmpty()) {
      flags.add("-Dfrc.sim.pose=" + formatPose(pose));
    }
    // 仅传已填写且适用的参数。数值范围和组合由 WorldOptions 校验。
    addNumber(flags, overrides, "wheelGrip");
    addNumber(flags, overrides, "wheelWearMm");
    if (world.equals("practice")) {
      addNumber(flags, overrides, "frameClearanceMm");
    }

    String battery = overrides.get("battery");
    if (battery != null) {
      requireChoice("电池模型", battery, BATTERIES);
      flags.add("-Pbattery=" + battery);
    }
    String streams = overrides.get("frc.sim.vision.streams");
    if (streams != null) {
      requireChoice("相机视频流开关", streams, STREAMS);
      flags.add("-Dfrc.sim.vision.streams=" + streams);
    }
    String seed = overrides.get("frc.sim.seed");
    if (seed != null) {
      flags.add("-Dfrc.sim.seed=" + parseSeed(seed));
    }
    return new Gradle(Task.SIM, flags.toArray(String[]::new));
  }

  private static String formatPose(List<String> coordinates) {
    if (coordinates.size() != 3) {
      throw new IllegalArgumentException("请填写 X、Y、朝向");
    }
    for (var value : coordinates) {
      checkNumber("X、Y 和朝向", value);
    }
    return String.join(",", coordinates);
  }

  private static void addNumber(List<String> flags, Map<String, String> overrides, String key) {
    String value = overrides.get(key);
    if (value == null) {
      return;
    }
    checkNumber(key, value);
    flags.add("-P" + key + "=" + value);
  }

  private static void requireChoice(String label, String value, List<String> choices) {
    if (value.isEmpty() || !choices.contains(value)) {
      throw new IllegalArgumentException("请选择" + label);
    }
  }

  private static long parseSeed(String value) {
    try {
      return Long.parseLong(value);
    } catch (NumberFormatException invalid) {
      throw new IllegalArgumentException("随机种子应为 64 位有符号整数");
    }
  }

  private static void checkNumber(String label, String value) {
    if (!value.matches("[+-]?(?:[0-9]+\\.?[0-9]*|\\.[0-9]+)")
        || !Double.isFinite(Double.parseDouble(value))) {
      throw new IllegalArgumentException(label + "需要填写有限数值");
    }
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

  private boolean busy() {
    return startTime != 0 && !finished;
  }

  String status() {
    if (!busy()) {
      return result;
    }
    String title = task.running;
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
      result = runWrapper();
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

  private String runWrapper() throws IOException, InterruptedException {
    if (task == Task.SIM && !portAvailable()) {
      return "5810 端口被占用，请先关闭已有的仿真";
    }

    // 启动与停止共用这把锁，避免在取消后又创建进程。
    synchronized (this) {
      if (stopping) {
        return "已取消启动";
      }
      process = processBuilder().start();
    }
    process.getOutputStream().close();
    try (var input = process.inputReader()) {
      input.lines().forEach(this::append);
    }
    int exitCode = process.waitFor();
    if (task == Task.SIM && !awaitRelease()) {
      return "5810 仍被占用，请核对仿真是否退出";
    }
    return finishTask(exitCode);
  }

  private String finishTask(int exitCode) {
    if (stopping) {
      return "已停止仿真";
    }
    if (exitCode != 0) {
      return "失败 (" + exitCode + ")  " + firstError + "  按 L 查看输出";
    }
    if (task == Task.SIM && !ready) {
      return "仿真未启动  " + firstError + "  按 L 查看输出";
    }
    success = true;
    return task.completed;
  }

  synchronized void stopSimulation() {
    if (task != Task.SIM || !busy() || stopping) {
      return;
    }
    stopping = true;
    if (process == null) {
      return;
    }
    // 断开本次 Wrapper 客户端，让单次 Gradle Daemon 自行取消 JavaExec。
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

  private boolean awaitRelease() throws InterruptedException {
    if (!stopping) {
      return portAvailable();
    }
    for (int attempt = 0; attempt < 100; attempt++) {
      if (portAvailable() && children.stream().noneMatch(ProcessHandle::isAlive)) {
        return true;
      }
      Thread.sleep(100);
    }
    if (children.stream().anyMatch(ProcessHandle::isAlive)) {
      throw new IllegalStateException("仍有子进程未退出，请核对后重试");
    }
    return portAvailable();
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

  // 仅读本任务输出，保留首错和有界的末尾，过滤终端控制符。
  synchronized List<String> output() {
    var copy = new ArrayList<String>();
    copy.add("$ " + command());
    if (dropped > 0) {
      copy.add("… 已省略前 " + dropped + " 行");
    }
    if (dropped > 0 && !firstError.isBlank()) {
      copy.add(firstError);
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
      metadata.put(line.substring("launcher.".length(), split), line.substring(split + 1));
    }
    if (task == Task.SIM && line.contains("Robot program startup complete")) {
      ready = true;
    }
    recordError(line);

    if (lines.size() >= 1500) {
      lines.removeFirst();
      dropped++;
    }
    lines.add(line);
  }

  private void recordError(String line) {
    // WPILib 构造机器人失败时，Gradle 仍可能正常退出。保留原始异常说明。
    if (task == Task.SIM && line.contains("Unhandled exception instantiating robot")) {
      firstError = line.replaceFirst("^.*?Exception: ", "");
      return;
    }
    if (!firstError.isBlank() || line.isBlank()) {
      return;
    }
    if (explainNext
        || line.contains(": error:")
        || line.contains(": 错误:")
        || line.contains("Exception in thread")
        || line.startsWith("ERROR:")) {
      firstError = line.strip();
    }
    explainNext = line.contains("What went wrong:");
  }
}
