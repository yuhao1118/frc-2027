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
import java.util.LinkedHashMap;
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

    Row(String label, String... choices) {
      this.label = label;
      this.choices = List.of(choices);
    }

    boolean numeric() {
      return switch (this) {
        case X, Y, YAW, GRIP, WEAR, CLEARANCE, SEED -> true;
        default -> false;
      };
    }
  }

  private final Map<Row, String> values = new EnumMap<>(Row.class);
  private final Screen screen;
  private volatile Gradle job;
  private boolean handled;
  boolean previewing;
  private boolean exit;
  Page page = Page.SIM;
  Row focus = Row.DRIVER;
  boolean expanded;
  String edit;
  String message = "";
  Project project;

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
      try (var terminal =
          TerminalBuilder.builder().system(true).provider("ffm").dumb(false).build()) {
        new Launcher(terminal).run(terminal);
      }
    } catch (IOException | IllegalStateException error) {
      System.err.println("无法打开工作台  " + error.getMessage());
      System.exit(1);
    }
  }

  private Launcher(Terminal terminal) {
    screen = new Screen(terminal);
  }

  private void run(Terminal terminal) {
    var input = new BindingReader(terminal.reader());
    var keys = keys();
    var saved = terminal.enterRawMode();
    Thread cleanup = Thread.ofPlatform().unstarted(this::stop);
    Runtime.getRuntime().addShutdownHook(cleanup);
    try {
      terminal.puts(enter_ca_mode);
      terminal.puts(keypad_xmit);
      terminal.puts(cursor_invisible);
      terminal.trackMouse(Terminal.MouseTracking.Normal);
      terminal.flush();
      start(Gradle.query());
      boolean dirty = true;
      long version = -1;
      String status = "";
      var size = terminal.getSize();
      while (!exit) {
        if (!job.busy() && !handled) {
          finish();
          dirty = true;
        }
        // 空闲时只等输入。长日志展开时也只在内容变化后重新排版。
        if (dirty
            || !size.equals(terminal.getSize())
            || !status.equals(job.status())
            || (screen.open && version != job.outputVersion)) {
          size = terminal.getSize();
          version = job.outputVersion;
          status = job.status();
          screen.draw(this, job);
          dirty = false;
        }
        int next = input.peekCharacter(100);
        if (next == -1) {
          break;
        }
        if (next < 0) {
          continue;
        }
        String key = input.readBinding(keys);
        if (key == null) {
          break;
        }
        dirty = true;
        if (key.equals("mouse")) {
          mouse(terminal.readMouseEvent(input::readCharacter, input.getLastBinding()));
        } else if (!screen.tooSmall()
            || key.equals("interrupt")
            || input.getLastBinding().equalsIgnoreCase("q")) {
          key(key, input.getLastBinding());
        }
      }
    } finally {
      stop();
      terminal.trackMouse(Terminal.MouseTracking.Off);
      terminal.puts(cursor_normal);
      terminal.puts(keypad_local);
      terminal.puts(exit_ca_mode);
      terminal.flush();
      terminal.setAttributes(saved);
      Runtime.getRuntime().removeShutdownHook(cleanup);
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
    keys.bind("mouse", "\033[M", "\033[<");
    return keys;
  }

  List<Row> rows() {
    if (page == Page.CHECK) {
      return List.of(Row.SCOPE, Row.ACTION);
    }
    if (page == Page.ROBOT) {
      return List.of(Row.TEAM, Row.TARGET_WORLD, Row.ACTION);
    }
    var rows = new ArrayList<>(List.of(Row.DRIVER, Row.WORLD, Row.POSITION));
    if (customPose()) {
      rows.addAll(List.of(Row.X, Row.Y, Row.YAW));
    }
    rows.add(Row.ADVANCED);
    if (expanded) {
      rows.add(Row.GRIP);
      rows.add(Row.WEAR);
      if (value(Row.WORLD).equals("practice")) {
        rows.add(Row.CLEARANCE);
      }
      rows.addAll(List.of(Row.BATTERY, Row.STREAMS, Row.SEED, Row.RESET));
    }
    rows.add(Row.ACTION);
    return rows;
  }

  List<String> choices(Row row) {
    if (row == Row.WORLD || row == Row.TARGET_WORLD) {
      if (project == null) {
        return List.of();
      }
      return project.worlds();
    }
    if (row == Row.TEAM) {
      if (project == null) {
        return List.of();
      }
      return project.teams();
    }
    return row.choices;
  }

  String value(Row row) {
    if (values.containsKey(row)) {
      return values.get(row);
    }
    if (row.choices.isEmpty()) {
      return "";
    }
    return row.choices.getFirst();
  }

  private boolean customPose() {
    return value(Row.POSITION).equals("自定义");
  }

  Map<String, String> overrides() {
    var result = new LinkedHashMap<String, String>();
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

  private Gradle selection() {
    if (page == Page.CHECK) {
      return Gradle.compile(value(Row.SCOPE).equals("构建与测试"));
    }
    if (project == null) {
      throw new IllegalArgumentException("未读取到工程选项，按 R 重试");
    }
    if (page == Page.ROBOT) {
      return Gradle.deploy(project, value(Row.TEAM), value(Row.TARGET_WORLD));
    }
    var pose = List.<String>of();
    if (customPose()) {
      pose = List.of(value(Row.X), value(Row.Y), value(Row.YAW));
    }
    String driver = "gui";
    if (value(Row.DRIVER).equals("FIRST Driver Station")) {
      driver = "ds";
    }
    return Gradle.simulate(project, driver, value(Row.WORLD), pose, overrides());
  }

  String action() {
    if (job.busy() && job.task == Task.SIM) {
      return "停止仿真";
    }
    if (page == Page.ROBOT) {
      return "下载";
    }
    if (page == Page.SIM) {
      return "启动仿真";
    }
    if (value(Row.SCOPE).equals("快速编译")) {
      return "开始编译";
    }
    return "开始构建";
  }

  String preview() {
    try {
      return "$ " + selection().command();
    } catch (IllegalArgumentException error) {
      return error.getMessage();
    }
  }

  private void start(Gradle next) {
    message = "";
    previewing = false;
    screen.follow();
    handled = false;
    job = next;
    job.start();
  }

  private void finish() {
    handled = true;
    if (job.task == Task.DEPLOY) {
      focus = Row.TEAM;
    }
    if (job.task == Task.QUERY) {
      if (!job.success) {
        message = job.status() + "  R 重试";
        return;
      }
      try {
        project = Project.read(job.metadata);
        values.put(Row.WORLD, project.world());
        values.put(Row.TARGET_WORLD, project.world());
        values.put(Row.TEAM, project.team());
        previewing = true;
        if (!project.world().equals("practice")) {
          values.remove(Row.CLEARANCE);
        }
      } catch (IllegalArgumentException error) {
        message = error.getMessage();
      }
    }
  }

  private void stop() {
    Gradle current = job;
    if (current != null) {
      current.stopSimulation();
    }
  }

  private void key(String key, String text) {
    if (key.equals("interrupt")) {
      if (job.busy()) {
        stop();
      } else {
        exit = true;
      }
      return;
    }
    if (edit != null) {
      editNumber(key, text);
      return;
    }
    if (text.equalsIgnoreCase("l")) {
      screen.toggleLog();
    } else if (key.equals("pgup")) {
      screen.scroll(1);
    } else if (key.equals("pgdown")) {
      screen.scroll(-1);
    } else if (screen.open && text.equalsIgnoreCase("c")) {
      copy();
    } else if (!handled) {
      if (key.equals("enter") && focus == Row.ACTION) {
        stop();
      }
    } else if (text.equalsIgnoreCase("q")) {
      exit = true;
    } else if (text.equalsIgnoreCase("r")) {
      project = null;
      values.remove(Row.TEAM);
      values.remove(Row.WORLD);
      values.remove(Row.TARGET_WORLD);
      focus = rows().getFirst();
      start(Gradle.query());
    } else if (focus.numeric() && text.matches("[0-9+.\\-]")) {
      edit = text;
    } else if (text.matches("[123]")) {
      page(Page.values()[Integer.parseInt(text) - 1]);
    } else {
      navigate(key);
    }
  }

  private void navigate(String key) {
    var rows = rows();
    switch (key) {
      case "up" -> focus = rows.get(Math.floorMod(rows.indexOf(focus) - 1, rows.size()));
      case "down" -> focus = rows.get((rows.indexOf(focus) + 1) % rows.size());
      case "left", "right" -> {
        var choices = choices(focus);
        if (!choices.isEmpty()) {
          int offset = 1;
          if (key.equals("left")) {
            offset = -1;
          }
          int index = Math.floorMod(choices.indexOf(value(focus)) + offset, choices.size());
          select(focus, choices.get(index));
        } else if (focus == Row.ADVANCED) {
          expanded = key.equals("right");
        }
      }
      case "enter" -> activate(focus);
    }
  }

  private void editNumber(String key, String text) {
    switch (key) {
      case "escape" -> edit = null;
      case "erase" -> {
        if (!edit.isEmpty()) {
          edit = edit.substring(0, edit.length() - 1);
        }
      }
      case "clear" -> edit = "";
      case "enter", "up", "down" -> {
        values.put(focus, edit);
        edit = null;
        changed();
        if (key.equals("up")) {
          navigate("up");
        } else {
          navigate("down");
        }
      }
      case "text" -> {
        if (edit.length() < 32 && text.matches("[0-9+.\\-]")) {
          edit += text;
        }
      }
    }
  }

  void page(Page next) {
    page = next;
    focus = rows().getFirst();
    changed();
  }

  void select(Row row, String choice) {
    focus = row;
    values.put(row, choice);
    if (row == Row.WORLD && !choice.equals("practice")) {
      values.remove(Row.CLEARANCE);
    }
    changed();
  }

  private void changed() {
    message = "";
    previewing = true;
    screen.follow();
  }

  List<String> log() {
    if (previewing) {
      return List.of(preview());
    }
    return job.output();
  }

  void activate(Row row) {
    focus = row;
    if (row.numeric()) {
      edit = value(row);
    } else if (row == Row.ADVANCED) {
      expanded = !expanded;
    } else if (row == Row.RESET) {
      for (var option :
          List.of(Row.GRIP, Row.WEAR, Row.CLEARANCE, Row.BATTERY, Row.STREAMS, Row.SEED)) {
        values.remove(option);
      }
      changed();
    } else if (row == Row.ACTION) {
      // 子进程可能在等按键时退出。等 finish 移走下载焦点后，才接受下一次操作。
      if (!handled) {
        stop();
        return;
      }
      try {
        start(selection());
      } catch (IllegalArgumentException error) {
        message = error.getMessage();
      }
    }
  }

  private void mouse(MouseEvent event) {
    if (event.getType() == MouseEvent.Type.Wheel) {
      if (event.getButton() == MouseEvent.Button.WheelUp) {
        screen.scroll(1);
      } else {
        screen.scroll(-1);
      }
    } else if (event.getType() == MouseEvent.Type.Pressed
        && event.getButton() == MouseEvent.Button.Button1) {
      screen.click(event.getX(), event.getY());
    }
  }

  private void copy() {
    try {
      var content = new StringSelection(String.join(System.lineSeparator(), log()));
      Toolkit.getDefaultToolkit().getSystemClipboard().setContents(content, null);
      message = "已复制";
    } catch (IllegalStateException | UnsupportedOperationException unavailable) {
      message = "剪贴板不可用，可用终端复制";
    }
  }
}
