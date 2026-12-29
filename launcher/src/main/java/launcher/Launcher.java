// 工作台只保存这次会话的选择。按键和鼠标走相同的动作入口。
// 终端线程负责输入和显示，Gradle 在后台运行，任何时刻只允许一个任务。
package launcher;

import static org.jline.utils.InfoCmp.Capability.cursor_invisible;
import static org.jline.utils.InfoCmp.Capability.cursor_normal;
import static org.jline.utils.InfoCmp.Capability.enter_ca_mode;
import static org.jline.utils.InfoCmp.Capability.exit_ca_mode;
import static org.jline.utils.InfoCmp.Capability.keypad_local;
import static org.jline.utils.InfoCmp.Capability.keypad_xmit;

import java.awt.Toolkit;
import java.awt.datatransfer.StringSelection;
import java.io.IOException;
import java.nio.channels.FileChannel;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import launcher.Gradle.Project;
import launcher.Gradle.Task;
import org.jline.keymap.BindingReader;
import org.jline.keymap.KeyMap;
import org.jline.terminal.MouseEvent;
import org.jline.terminal.Terminal;
import org.jline.terminal.TerminalBuilder;

public final class Launcher {
  enum Page {
    SIM("本地仿真"),
    ROBOT("实车下载"),
    CHECK("编译与检查");

    final String title;

    Page(String title) {
      this.title = title;
    }
  }

  enum Row {
    DRIVER("驾驶方式", "SimGUI", "FIRST Driver Station"),
    WORLD("场地"),
    POSITION("初始位置", "场地默认", "自定义"),
    X("X (m)"),
    Y("Y (m)"),
    YAW("朝向 (°)"),
    ADVANCED("高级设置"),
    GRIP("抓地倍率"),
    WEAR("轮胎磨损 (mm)"),
    CLEARANCE("新轮梁高 (mm)"),
    BATTERY("电池模型", "默认", "AGM", "WPILib"),
    STREAMS("相机视频流", "默认", "开启", "关闭"),
    SEED("随机种子"),
    RESET("恢复默认"),
    TEAM("队号"),
    TARGET_WORLD("场地"),
    SCOPE("检查范围", "快速编译", "构建与测试"),
    ACTION("");

    final String label;
    final List<String> choices;
    final String initial;

    Row(String label, String... choices) {
      this.label = label;
      this.choices = List.of(choices);
      initial = this.choices.isEmpty() ? "" : this.choices.getFirst();
    }

    boolean numeric() {
      return switch (this) {
        case X, Y, YAW, GRIP, WEAR, CLEARANCE, SEED -> true;
        default -> false;
      };
    }
  }

  private static final List<Row> ADVANCED_FIELDS =
      List.of(Row.GRIP, Row.WEAR, Row.CLEARANCE, Row.BATTERY, Row.STREAMS, Row.SEED);

  // 只有终端线程处理完结果，才允许再次提交。子进程退出本身不解锁表单。
  private enum State {
    PREVIEW,
    RUNNING,
    RESULT
  }

  private final Map<Row, String> values = new EnumMap<>(Row.class);
  private final Terminal terminal;
  private final Screen screen;
  private volatile Gradle job;
  private State state = State.PREVIEW;
  private Project project;
  private String notice = "";
  private boolean exit;
  Page page = Page.SIM;
  Row focus = Row.DRIVER;
  boolean expanded;
  String edit;

  public static void main(String[] args) {
    try (var file =
            FileChannel.open(
                Path.of("launcher/.launcher.lock"),
                StandardOpenOption.CREATE,
                StandardOpenOption.WRITE);
        var lock = file.tryLock()) {
      if (lock == null) {
        throw new IllegalStateException("这个工程已经打开了工作台，请使用原来的窗口");
      }
      openTerminal();
    } catch (IOException | IllegalStateException error) {
      System.err.println("无法打开工作台  " + error.getMessage());
      System.exit(1);
    }
  }

  private static void openTerminal() throws IOException {
    try (var terminal =
        TerminalBuilder.builder().system(true).provider("ffm").dumb(false).build()) {
      new Launcher(terminal).run();
    }
  }

  private Launcher(Terminal terminal) {
    this.terminal = terminal;
    screen = new Screen(terminal);
  }

  private void run() {
    var saved = terminal.enterRawMode();
    Thread cleanup = Thread.ofPlatform().unstarted(this::stopSimulation);
    Runtime.getRuntime().addShutdownHook(cleanup);
    try {
      terminal.puts(enter_ca_mode);
      terminal.puts(keypad_xmit);
      terminal.puts(cursor_invisible);
      terminal.trackMouse(Terminal.MouseTracking.Normal);
      terminal.flush();
      reloadProject();
      eventLoop();
    } finally {
      stopSimulation();
      terminal.trackMouse(Terminal.MouseTracking.Off);
      terminal.puts(cursor_normal);
      terminal.puts(keypad_local);
      terminal.puts(exit_ca_mode);
      terminal.flush();
      terminal.setAttributes(saved);
      Runtime.getRuntime().removeShutdownHook(cleanup);
    }
  }

  private void eventLoop() {
    var input = new BindingReader(terminal.reader());
    var bindings = keys();
    while (!exit) {
      if (state == State.RUNNING && job.finished) {
        finishJob();
        screen.invalidate();
      }
      screen.refresh(this, status(), job.outputVersion);

      int next = input.peekCharacter(100);
      if (next == -1) {
        return;
      }
      if (next >= 0) {
        readInput(input, bindings);
        screen.invalidate();
      }
    }
  }

  private void readInput(BindingReader input, KeyMap<String> bindings) {
    String key = input.readBinding(bindings);
    if (key == null) {
      exit = true;
      return;
    }
    String text = input.getLastBinding();
    if (key.equals("mouse")) {
      mouse(terminal.readMouseEvent(input::readCharacter, text));
      return;
    }
    if (screen.tooSmall() && !key.equals("interrupt") && !key.equals("quit")) {
      return;
    }
    handleKey(key, text);
  }

  private void handleKey(String key, String text) {
    if (key.equals("interrupt")) {
      exit = !running();
      job.stopSimulation();
      return;
    }
    if (edit != null) {
      editNumber(key, text);
      return;
    }
    switch (key) {
      case "log" -> screen.toggleLog();
      case "pgup" -> screen.scroll(1);
      case "pgdown" -> screen.scroll(-1);
      case "copy" -> copyLog();
      case "enter" -> activate(focus);
      default -> navigate(key, text);
    }
  }

  private void navigate(String key, String text) {
    if (running()) {
      return;
    }
    switch (key) {
      case "quit" -> exit = true;
      case "reload" -> reloadProject();
      case "up" -> move(-1);
      case "down" -> move(1);
      case "left" -> cycle(focus, -1);
      case "right" -> cycle(focus, 1);
      case "text" -> typeOrSelectPage(text);
    }
  }

  private void typeOrSelectPage(String text) {
    if (focus.numeric() && text.matches("[0-9+.\\-]")) {
      edit = text;
      return;
    }
    if (text.matches("[123]")) {
      page(Page.values()[Integer.parseInt(text) - 1]);
    }
  }

  void activate(Row row) {
    if (row == Row.ACTION && simulating()) {
      job.stopSimulation();
      return;
    }
    if (running()) {
      return;
    }

    focus = row;
    if (row.numeric()) {
      edit = value(row);
      return;
    }
    switch (row) {
      case ACTION -> startSelection();
      case ADVANCED -> expanded = !expanded;
      case RESET -> {
        values.keySet().removeAll(ADVANCED_FIELDS);
        preview();
      }
    }
  }

  private void move(int step) {
    var rows = rows();
    focus = rows.get(Math.floorMod(rows.indexOf(focus) + step, rows.size()));
  }

  void cycle(Row row, int step) {
    if (row == Row.ADVANCED) {
      expanded = step > 0;
      return;
    }
    var choices = choices(row);
    if (choices.isEmpty()) {
      return;
    }
    int index = Math.floorMod(choices.indexOf(value(row)) + step, choices.size());
    select(row, choices.get(index));
  }

  private void editNumber(String key, String text) {
    switch (key) {
      case "escape" -> edit = null;
      case "clear" -> edit = "";
      case "erase" -> edit = edit.substring(0, Math.max(0, edit.length() - 1));
      case "enter", "up", "down" -> {
        values.put(focus, edit);
        edit = null;
        preview();
        int step = key.equals("up") ? -1 : 1;
        move(step);
      }
      case "text" -> {
        if (edit.length() < 32 && text.matches("[0-9+.\\-]")) {
          edit += text;
        }
      }
    }
  }

  private void mouse(MouseEvent event) {
    if (event.getType() == MouseEvent.Type.Wheel) {
      int direction = event.getButton() == MouseEvent.Button.WheelUp ? 1 : -1;
      screen.scroll(direction);
    } else if (event.getType() == MouseEvent.Type.Pressed
        && event.getButton() == MouseEvent.Button.Button1) {
      screen.click(event.getX(), event.getY());
    }
  }

  void page(Page next) {
    page = next;
    focus = rows().getFirst();
    preview();
  }

  void select(Row row, String choice) {
    focus = row;
    values.put(row, choice);
    if (row == Row.WORLD && !choice.equals("practice")) {
      values.remove(Row.CLEARANCE);
    }
    preview();
  }

  List<Row> rows() {
    return switch (page) {
      case CHECK -> List.of(Row.SCOPE, Row.ACTION);
      case ROBOT -> List.of(Row.TEAM, Row.TARGET_WORLD, Row.ACTION);
      case SIM -> simulationRows();
    };
  }

  private List<Row> simulationRows() {
    var rows = new ArrayList<>(List.of(Row.DRIVER, Row.WORLD, Row.POSITION));
    if (customPose()) {
      rows.addAll(List.of(Row.X, Row.Y, Row.YAW));
    }
    rows.add(Row.ADVANCED);
    if (expanded) {
      rows.addAll(ADVANCED_FIELDS);
      rows.add(Row.RESET);
    }
    if (!value(Row.WORLD).equals("practice")) {
      rows.remove(Row.CLEARANCE);
    }
    rows.add(Row.ACTION);
    return rows;
  }

  List<String> choices(Row row) {
    if (project == null) {
      return row.choices;
    }
    return switch (row) {
      case WORLD, TARGET_WORLD -> project.worlds();
      case TEAM -> project.teams();
      default -> row.choices;
    };
  }

  String value(Row row) {
    return values.getOrDefault(row, row.initial);
  }

  private boolean customPose() {
    return value(Row.POSITION).equals("自定义");
  }

  private void reloadProject() {
    project = null;
    values.keySet().removeAll(List.of(Row.TEAM, Row.WORLD, Row.TARGET_WORLD));
    focus = rows().getFirst();
    start(Gradle.query());
  }

  private void startSelection() {
    try {
      start(selection());
    } catch (IllegalArgumentException error) {
      notice = error.getMessage();
    }
  }

  private Gradle selection() {
    if (page == Page.CHECK && value(Row.SCOPE).equals("构建与测试")) {
      return Gradle.build();
    }
    if (page == Page.CHECK) {
      return Gradle.compile();
    }
    if (project == null) {
      throw new IllegalArgumentException("未读取到工程选项，按 R 重试");
    }
    if (page == Page.ROBOT) {
      return Gradle.deploy(project, value(Row.TEAM), value(Row.TARGET_WORLD));
    }
    String driver = value(Row.DRIVER).equals("SimGUI") ? "gui" : "ds";
    List<String> pose = List.of();
    if (customPose()) {
      pose = List.of(value(Row.X), value(Row.Y), value(Row.YAW));
    }
    return Gradle.simulate(project, driver, value(Row.WORLD), pose, overrides());
  }

  Map<String, String> overrides() {
    var result = new HashMap<String, String>();
    result.put("wheelGrip", value(Row.GRIP));
    result.put("wheelWearMm", value(Row.WEAR));
    result.put("frameClearanceMm", value(Row.CLEARANCE));
    result.put("frc.sim.seed", value(Row.SEED));
    result.values().removeIf(String::isBlank);
    switch (value(Row.BATTERY)) {
      case "AGM" -> result.put("battery", "agm");
      case "WPILib" -> result.put("battery", "wpilib");
    }
    switch (value(Row.STREAMS)) {
      case "开启" -> result.put("frc.sim.vision.streams", "true");
      case "关闭" -> result.put("frc.sim.vision.streams", "false");
    }
    return result;
  }

  boolean running() {
    return state == State.RUNNING;
  }

  boolean simulating() {
    return running() && job.task == Task.SIM;
  }

  private void start(Gradle next) {
    notice = "";
    screen.follow();
    state = State.RUNNING;
    job = next;
    job.start();
  }

  private void finishJob() {
    state = State.RESULT;
    switch (job.task) {
      case DEPLOY -> focus = Row.TEAM;
      case QUERY -> applyProject();
    }
  }

  private void applyProject() {
    if (!job.success) {
      notice = job.status() + "  R 重试";
      return;
    }
    try {
      project = Project.read(job.metadata);
    } catch (IllegalArgumentException error) {
      notice = error.getMessage();
      return;
    }
    if (!project.world().equals("practice")) {
      values.remove(Row.CLEARANCE);
    }
    values.put(Row.WORLD, project.world());
    values.put(Row.TARGET_WORLD, project.world());
    values.put(Row.TEAM, project.team());
    state = State.PREVIEW;
  }

  private void stopSimulation() {
    Gradle current = job;
    if (current != null) {
      current.stopSimulation();
    }
  }

  String action() {
    if (simulating()) {
      return "停止仿真";
    }
    if (page == Page.SIM) {
      return "启动仿真";
    }
    if (page == Page.ROBOT) {
      return "下载";
    }
    if (value(Row.SCOPE).equals("构建与测试")) {
      return "开始构建";
    }
    return "开始编译";
  }

  private void preview() {
    state = State.PREVIEW;
    notice = "";
    screen.follow();
  }

  private String status() {
    if (running()) {
      return job.status();
    }
    if (!notice.isEmpty()) {
      return notice;
    }
    if (state == State.RESULT) {
      return job.status();
    }
    if (project == null) {
      return "";
    }
    if (page == Page.ROBOT && !project.canDeploy()) {
      return "请核对 SystemCore 目标、队号及调试设置";
    }
    if (page == Page.SIM && !project.overrides().isEmpty()) {
      return "工程已设置 " + String.join(", ", project.overrides());
    }
    return "";
  }

  List<String> log() {
    if (state != State.PREVIEW) {
      return job.output();
    }
    try {
      return List.of("$ " + selection().command());
    } catch (IllegalArgumentException error) {
      return List.of(error.getMessage());
    }
  }

  private static KeyMap<String> keys() {
    var keys = new KeyMap<String>();
    keys.setNomatch("text");
    keys.setUnicode("text");
    keys.setAmbiguousTimeout(100);
    keys.bind("up", "\033[A", "\033OA");
    keys.bind("down", "\033[B", "\033OB", "\t");
    keys.bind("right", "\033[C", "\033OC");
    keys.bind("left", "\033[D", "\033OD");
    keys.bind("pgup", "\033[5~");
    keys.bind("pgdown", "\033[6~");
    keys.bind("enter", "\r", "\n");
    keys.bind("escape", "\033");
    keys.bind("interrupt", "\003");
    keys.bind("erase", "\b", "\177");
    keys.bind("clear", "\025");
    keys.bind("log", "l", "L");
    keys.bind("copy", "c", "C");
    keys.bind("quit", "q", "Q");
    keys.bind("reload", "r", "R");
    keys.bind("mouse", "\033[M", "\033[<");
    return keys;
  }

  private void copyLog() {
    if (!screen.open) {
      return;
    }
    try {
      var content = new StringSelection(String.join(System.lineSeparator(), log()));
      Toolkit.getDefaultToolkit().getSystemClipboard().setContents(content, null);
      notice = "已复制";
    } catch (IllegalStateException | UnsupportedOperationException unavailable) {
      notice = "剪贴板不可用，可用终端复制";
    }
  }
}
