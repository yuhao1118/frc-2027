// 工作台保存本次会话的选择。键盘和鼠标共用同一组动作。
// TamboUI 管理终端和事件循环，渲染线程处理任务结果后才允许再次提交。
package launcher;

import dev.tamboui.toolkit.app.ToolkitApp;
import dev.tamboui.toolkit.element.Element;
import dev.tamboui.toolkit.event.EventResult;
import dev.tamboui.tui.TuiConfig;
import dev.tamboui.tui.event.Event;
import dev.tamboui.tui.event.KeyCode;
import dev.tamboui.tui.event.KeyEvent;
import dev.tamboui.tui.event.MouseEvent;
import dev.tamboui.tui.event.MouseEventKind;
import dev.tamboui.tui.event.TextEditing;
import dev.tamboui.widgets.input.TextInputState;
import java.awt.Toolkit;
import java.awt.datatransfer.StringSelection;
import java.nio.channels.FileChannel;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.time.Duration;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import launcher.Gradle.Project;
import launcher.Gradle.Task;

public final class Launcher extends ToolkitApp {
  enum Page {
    SIM("本地仿真", "启动仿真"),
    ROBOT("实车下载", "下载"),
    CHECK("编译与检查", "开始编译");

    final String title;
    final String action;

    Page(String title, String action) {
      this.title = title;
      this.action = action;
    }
  }

  enum Row {
    DRIVER("驾驶方式", Gradle.DRIVERS),
    WORLD("场地"),
    POSITION("初始位置", List.of("field", "custom")),
    X("X (m)"),
    Y("Y (m)"),
    YAW("朝向 (°)"),
    ADVANCED("高级设置"),
    GRIP("抓地倍率"),
    WEAR("轮胎磨损 (mm)"),
    CLEARANCE("新轮梁高 (mm)"),
    BATTERY("电池模型", Gradle.BATTERIES),
    STREAMS("相机视频流", Gradle.STREAMS),
    SEED("随机种子"),
    RESET("恢复默认"),
    TEAM("队号"),
    TARGET_WORLD("场地"),
    SCOPE("检查范围", List.of(":compileJava", "build")),
    ACTION("");

    final String label;
    final List<String> choices;
    final String initial;

    Row(String label) {
      this(label, List.of());
    }

    Row(String label, List<String> choices) {
      this.label = label;
      this.choices = choices;
      initial = choices.stream().findFirst().orElse("");
    }

    boolean numeric() {
      return switch (this) {
        case X, Y, YAW, GRIP, WEAR, CLEARANCE, SEED -> true;
        default -> false;
      };
    }
  }

  // 显示、重置和生成参数共用这张表。EnumMap 按 Row 的声明顺序显示。
  private static final Map<Row, String> ADVANCED_FIELDS =
      new EnumMap<>(
          Map.of(
              Row.GRIP, "wheelGrip",
              Row.WEAR, "wheelWearMm",
              Row.CLEARANCE, "frameClearanceMm",
              Row.BATTERY, "battery",
              Row.STREAMS, "frc.sim.vision.streams",
              Row.SEED, "frc.sim.seed"));

  // 只有终端线程处理完结果，才允许再次提交。子进程退出本身不解锁表单。
  private enum State {
    PREVIEW,
    RUNNING,
    RESULT
  }

  private final Map<Row, String> values = new EnumMap<>(Row.class);
  private final Screen screen = new Screen(this);
  private final Thread cleanup = Thread.ofPlatform().unstarted(this::stopSimulation);
  private volatile Gradle job;
  private State state = State.PREVIEW;
  private Project project;
  private String notice = "";
  Page page = Page.SIM;
  Row focus = Row.DRIVER;
  boolean expanded;
  TextInputState edit;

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
      new Launcher().run();
    } catch (Exception error) {
      System.err.println("无法打开工作台  " + error.getMessage());
      System.exit(1);
    }
  }

  @Override
  protected TuiConfig configure() {
    return TuiConfig.builder()
        .mouseCapture(true)
        .bracketedPaste(true)
        .tickRate(Duration.ofMillis(150))
        .build();
  }

  @Override
  protected void onStart() {
    Runtime.getRuntime().addShutdownHook(cleanup);
    runner().eventRouter().addGlobalHandler(this::handleEvent);
    reloadProject();
  }

  @Override
  protected void onStop() {
    stopSimulation();
    Runtime.getRuntime().removeShutdownHook(cleanup);
  }

  @Override
  protected Element render() {
    if (running() && job.finished) {
      finishJob();
    }
    return screen.draw(runner().tuiRunner().terminal().area(), status());
  }

  private EventResult handleEvent(Event event) {
    switch (event) {
      case MouseEvent mouse when mouse.kind() == MouseEventKind.SCROLL_UP ->
          screen.scroll(KeyCode.PAGE_UP);
      case MouseEvent mouse when mouse.kind() == MouseEventKind.SCROLL_DOWN ->
          screen.scroll(KeyCode.PAGE_DOWN);
      case KeyEvent key when key.isCtrlC() && running() -> job.stopSimulation();
      case KeyEvent key when key.isCtrlC() -> quit();
      case KeyEvent key when key.isCharIgnoreCase('q') && edit == null && !running() -> quit();
      case KeyEvent key when key.isPressOrRepeat() -> handleKey(key);
      default -> {
        return EventResult.UNHANDLED;
      }
    }
    // 任务执行期间也要消费 Q 和 Ctrl+C，避免框架直接关闭工作台。
    return EventResult.HANDLED;
  }

  private void handleKey(KeyEvent key) {
    if (screen.tooSmall) {
      return;
    }
    if (edit != null) {
      editNumber(key);
      return;
    }
    switch (key.code()) {
      case PAGE_UP, PAGE_DOWN -> screen.scroll(key.code());
      case ENTER -> activate(focus);
      case CHAR -> handleCharacter(key);
      default -> navigate(key.code());
    }
  }

  private void navigate(KeyCode key) {
    if (running()) {
      return;
    }
    switch (key) {
      case UP -> moveFocus(-1);
      case DOWN, TAB -> moveFocus(1);
      case LEFT -> cycle(focus, -1);
      case RIGHT -> cycle(focus, 1);
    }
  }

  private void handleCharacter(KeyEvent key) {
    if (key.isCharIgnoreCase('l')) {
      screen.toggleLog();
      return;
    }
    if (key.isCharIgnoreCase('c')) {
      copyLog();
      return;
    }
    if (running()) {
      return;
    }
    if (focus.numeric() && numericCharacter(key.codePoint())) {
      edit = new TextInputState(key.string());
      return;
    }
    switch (key.codePoint()) {
      case 'r', 'R' -> reloadProject();
      case '1' -> switchPage(Page.SIM);
      case '2' -> switchPage(Page.ROBOT);
      case '3' -> switchPage(Page.CHECK);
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
      edit = new TextInputState(value(row));
      return;
    }
    switch (row) {
      case ACTION -> {
        try {
          start(createSelectedJob());
        } catch (IllegalArgumentException error) {
          notice = error.getMessage();
        }
      }
      case ADVANCED -> expanded = !expanded;
      case RESET -> {
        values.keySet().removeAll(ADVANCED_FIELDS.keySet());
        showPreview();
      }
    }
  }

  private void moveFocus(int step) {
    var visibleRows = rows();
    int next = Math.floorMod(visibleRows.indexOf(focus) + step, visibleRows.size());
    focus = visibleRows.get(next);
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

  private static boolean numericCharacter(int ch) {
    return "0123456789.+-".indexOf(ch) >= 0;
  }

  private void editNumber(KeyEvent key) {
    if (key.hasCtrl() && key.isChar('u')) {
      edit.clear();
      return;
    }
    switch (key.code()) {
      case ESCAPE -> edit = null;
      case ENTER, TAB, UP, DOWN -> {
        values.put(focus, edit.text());
        edit = null;
        showPreview();
        int step = key.code() == KeyCode.UP ? -1 : 1;
        moveFocus(step);
      }
      default -> TextEditing.handle(edit, key, ch -> edit.length() < 32 && numericCharacter(ch));
    }
  }

  void switchPage(Page next) {
    page = next;
    focus = rows().getFirst();
    showPreview();
  }

  void select(Row row, String choice) {
    focus = row;
    setChoice(row, choice);
    showPreview();
  }

  private void setChoice(Row row, String choice) {
    values.put(row, choice);
    if (row == Row.WORLD && !choice.equals("practice")) {
      values.remove(Row.CLEARANCE);
    }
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
      rows.addAll(ADVANCED_FIELDS.keySet());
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
    return value(Row.POSITION).equals("custom");
  }

  private void reloadProject() {
    project = null;
    values.keySet().removeAll(List.of(Row.TEAM, Row.WORLD, Row.TARGET_WORLD));
    focus = rows().getFirst();
    start(Gradle.query());
  }

  boolean fullBuild() {
    return page == Page.CHECK && value(Row.SCOPE).equals("build");
  }

  private Gradle createSelectedJob() {
    if (fullBuild()) {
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
    List<String> pose = List.of();
    if (customPose()) {
      pose = List.of(value(Row.X), value(Row.Y), value(Row.YAW));
    }
    return Gradle.simulate(project, value(Row.DRIVER), value(Row.WORLD), pose, overrides());
  }

  Map<String, String> overrides() {
    var result = new HashMap<String, String>();
    for (var field : ADVANCED_FIELDS.entrySet()) {
      String setting = value(field.getKey());
      if (!setting.isBlank()) {
        result.put(field.getValue(), setting);
      }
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
    screen.scrollLogToBottom();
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
    setChoice(Row.WORLD, project.world());
    setChoice(Row.TARGET_WORLD, project.world());
    setChoice(Row.TEAM, project.team());
    showPreview();
  }

  private void stopSimulation() {
    Gradle current = job;
    if (current != null) {
      current.stopSimulation();
    }
  }

  private void showPreview() {
    state = State.PREVIEW;
    notice = "";
    screen.scrollLogToBottom();
  }

  private String status() {
    if (!running() && !notice.isEmpty()) {
      return notice;
    }
    if (state != State.PREVIEW) {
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
      return List.of("$ " + createSelectedJob().command());
    } catch (IllegalArgumentException error) {
      return List.of(error.getMessage());
    }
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
