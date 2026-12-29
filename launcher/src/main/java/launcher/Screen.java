// 按终端列宽排版任务和日志，选项过多时让焦点留在可见区域。
// 点击区域跟随本次绘制，鼠标与键盘使用相同的选项和动作。
package launcher;

import java.util.ArrayList;
import java.util.List;
import launcher.Gradle.Task;
import launcher.Launcher.Page;
import launcher.Launcher.Row;
import org.jline.terminal.Terminal;
import org.jline.utils.AttributedString;
import org.jline.utils.AttributedStringBuilder;
import org.jline.utils.AttributedStyle;
import org.jline.utils.Display;

final class Screen {
  private static final AttributedStyle PLAIN = AttributedStyle.DEFAULT;
  private static final AttributedStyle SELECTED = PLAIN.inverse().bold();
  private static final AttributedStyle ACCENT = PLAIN.foreground(AttributedStyle.CYAN).bold();

  private record Hit(int row, int from, int to, Runnable select) {}

  private final Terminal terminal;
  private final Display display;
  private final List<Hit> targets = new ArrayList<>();
  private final List<AttributedString> lines = new ArrayList<>();
  private int width;
  private int logHeight;
  private int logEnd;
  private int totalLines;
  private boolean locked;
  boolean open;

  Screen(Terminal terminal) {
    this.terminal = terminal;
    display = new Display(terminal, true);
  }

  void click(int x, int y) {
    for (var hit : targets) {
      if (y == hit.row && x >= hit.from && x < hit.to) {
        hit.select.run();
        return;
      }
    }
  }

  void toggleLog() {
    open = !open;
    follow();
  }

  void follow() {
    logEnd = Integer.MAX_VALUE;
  }

  void scroll(int direction) {
    if (!open) {
      return;
    }
    int step = Math.max(1, logHeight - 1);
    logEnd = Math.max(logHeight, Math.min(totalLines, logEnd) - step * direction);
  }

  boolean tooSmall() {
    return terminal.getRows() < 12 || terminal.getColumns() < 44;
  }

  void draw(Launcher app, Gradle job) {
    var size = terminal.getSize();
    int height = size.getRows();
    width = Math.max(1, size.getColumns() - 1);
    lines.clear();
    targets.clear();
    locked = job.busy() || app.edit != null;
    if (tooSmall()) {
      add("请放大终端至 44 列、12 行");
    } else {
      boolean sidebar = width >= 72 && height >= 18;
      header(app, sidebar);
      // 留出输出栏和两行按键提示，展开日志时至少还能看到三行表单。
      int room = height - lines.size() - 5;
      logHeight = 0;
      if (open) {
        logHeight = Math.min(Math.min(12, height / 3), room - 3);
      }
      form(app, job, room - logHeight, sidebar);
      output(app, job);
      help(app, job);
    }
    display.resize(size);
    display.update(lines, -1);
  }

  private void header(Launcher app, boolean sidebar) {
    var title =
        new AttributedStringBuilder().append(" >_ ", ACCENT).append("frc-2027  ", PLAIN.bold());
    add(title.append("─".repeat(width - title.columnLength())));
    if (sidebar) {
      return;
    }
    var nav = new AttributedStringBuilder();
    for (Page page : Page.values()) {
      tab(nav, app, page);
    }
    add(nav);
  }

  private void output(Launcher app, Gradle job) {
    String divider = "─".repeat(width);
    add(divider);
    var summary = new AttributedStringBuilder();
    String label = open ? " ▾ Gradle 输出  L " : " ▸ Gradle 输出  L ";
    link(summary, label, PLAIN.bold(), this::toggleLog);
    add(summary.append("  ").append(message(app, job)));
    if (open) {
      logs(app.log());
    }
    add(divider);
  }

  private static String message(Launcher app, Gradle job) {
    if (!app.message.isEmpty() && !job.busy()) {
      return app.message;
    }
    if (!app.previewing) {
      return job.status();
    }
    if (app.project == null) {
      return "";
    }
    if (app.page == Page.ROBOT && !app.project.canDeploy()) {
      return "请核对 SystemCore 目标、队号及调试设置";
    }
    if (app.page == Page.SIM && !app.project.overrides().isEmpty()) {
      return "工程已设置 " + String.join(", ", app.project.overrides());
    }
    return "";
  }

  private void help(Launcher app, Gradle job) {
    boolean busy = job.busy();
    if (app.edit != null) {
      hint(" 输入数值    Enter 完成    Esc 取消    Ctrl+U 清空", " Enter 完成   Esc 取消   Ctrl+U 清空");
    } else if (busy && job.task == Task.SIM) {
      hint(" Enter 停止仿真    L 收放输出", " L 收放输出");
    } else if (busy) {
      add(" L 收放输出");
    } else {
      hint(" ↑↓ 移动   ←→ 选择   Enter 确定   Q 退出   R 重读工程", " ↑↓ 移动  ←→ 选  Enter 确定  Q 退  R 重读");
    }
    if (open) {
      add(" PgUp/PgDn 翻页    C 复制    " + Math.min(logEnd, totalLines) + " / " + totalLines);
    } else if (app.focus.numeric() && app.edit == null) {
      add(" 直接键入替换数值，回车编辑原值");
    } else {
      add("");
    }
  }

  private void hint(String full, String compact) {
    String text = width < 55 ? compact : full;
    add(text);
  }

  private void form(Launcher app, Gradle job, int room, boolean sidebar) {
    var rows = app.rows();
    int offset = Math.max(0, Math.min(rows.indexOf(app.focus) - room / 2, rows.size() - room));
    int gap = room >= rows.size() * 2 + 1 ? 2 : 1;
    int top = rows.size() < room ? 1 : 0;
    var pages = Page.values();
    for (int i = 0; i < room; i++) {
      var line = new AttributedStringBuilder();
      if (sidebar) {
        if (i % 2 == 1 && i / 2 < pages.length) {
          tab(line, app, pages[i / 2]);
        }
        pad(line, 18);
        line.append("│ ");
      }
      int index = offset + (i - top) / gap;
      if (i >= top && (i - top) % gap == 0 && index < rows.size()) {
        field(line, app, job, rows.get(index));
      }
      add(line);
    }
  }

  private void tab(AttributedStringBuilder line, Launcher app, Page page) {
    var style = page == app.page ? SELECTED : PLAIN;
    String title = " " + (page.ordinal() + 1) + " " + page.title + " ";
    line.append(" ");
    option(line, title, style, () -> app.page(page));
  }

  private void field(AttributedStringBuilder line, Launcher app, Gradle job, Row row) {
    boolean focused = row == app.focus;
    var style = focused ? ACCENT : PLAIN;
    String marker = focused ? " > " : "   ";
    line.append(marker, style);
    Runnable activate = () -> app.activate(row);
    if (row == Row.ACTION) {
      String title = "  " + app.action() + "  ";
      if (app.edit != null || (locked && job.task != Task.SIM)) {
        line.append(title, PLAIN.faint());
      } else {
        link(line, title, SELECTED, activate);
      }
      return;
    }
    if (row == Row.ADVANCED) {
      String arrow = app.expanded ? "▾ " : "▸ ";
      String title = arrow + row.label;
      int count = app.overrides().size();
      if (count > 0) {
        title += "  " + count + " 项已修改";
      }
      option(line, title, PLAIN.bold(), activate);
      return;
    }
    if (row == Row.RESET) {
      option(line, row.label, PLAIN.bold(), activate);
      return;
    }
    int start = line.columnLength();
    line.append(row.label, style);
    pad(line, start + 12);
    if (row.numeric()) {
      String text = app.value(row);
      if (focused && app.edit != null) {
        text = app.edit + "▏";
        style = SELECTED;
      } else if (text.isEmpty()) {
        text =
            switch (row) {
              case X, Y, YAW -> "输入数值";
              default -> "默认";
            };
      }
      option(line, " " + text + " ", style.underline(), activate);
    } else {
      choices(line, app, row);
    }
  }

  private void choices(AttributedStringBuilder line, Launcher app, Row row) {
    var choices = app.choices(row);
    if (choices.isEmpty()) {
      line.append(" …");
      return;
    }
    int needed = 0;
    for (var choice : choices) {
      needed += new AttributedString(label(choice)).columnLength() + 2;
    }
    String current = app.value(row);
    if (needed + line.columnLength() > width) {
      int index = choices.indexOf(current);
      String before = choices.get(Math.floorMod(index - 1, choices.size()));
      String after = choices.get((index + 1) % choices.size());
      option(line, " ‹ ", ACCENT, () -> app.select(row, before));
      option(line, " " + label(current) + " ", PLAIN.underline(), () -> app.select(row, after));
      option(line, " › ", ACCENT, () -> app.select(row, after));
      return;
    }
    var selected = app.focus == row ? SELECTED : PLAIN.bold().underline();
    for (var choice : choices) {
      var style = current.equals(choice) ? selected : PLAIN;
      option(line, " " + label(choice) + " ", style, () -> app.select(row, choice));
    }
  }

  private static String label(String id) {
    if (id.equals("practice")) {
      return "综合训练场";
    }
    return id;
  }

  private void option(
      AttributedStringBuilder line, String text, AttributedStyle style, Runnable click) {
    if (locked) {
      line.append(text, style);
    } else {
      link(line, text, style, click);
    }
  }

  private void link(
      AttributedStringBuilder line, String text, AttributedStyle style, Runnable click) {
    int from = line.columnLength();
    line.append(text, style);
    targets.add(new Hit(lines.size(), from, line.columnLength(), click));
  }

  private void logs(List<String> output) {
    var wrapped = new ArrayList<AttributedString>();
    int columns = width - 2;
    for (String line : output) {
      if (!line.startsWith("$ ")) {
        wrapped.addAll(new AttributedString(line).columnSplitLength(columns));
        continue;
      }
      // 按参数换行，保留原始命令供复制。
      var command = new AttributedStringBuilder();
      for (var token : line.split(" ")) {
        if (command.columnLength() + token.length() + 1 > columns) {
          wrapped.addAll(command.columnSplitLength(columns));
          command = new AttributedStringBuilder();
        }
        command.append(token).append(" ");
      }
      wrapped.addAll(command.columnSplitLength(columns));
    }
    totalLines = wrapped.size();
    if (logEnd >= totalLines) {
      follow();
    }
    int end = Math.min(totalLines, logEnd);
    int start = Math.max(0, end - logHeight);
    for (var line : wrapped.subList(start, end)) {
      add(" " + line);
    }
    for (int i = end - start; i < logHeight; i++) {
      add("");
    }
  }

  private static void pad(AttributedStringBuilder line, int col) {
    line.append(" ".repeat(Math.max(1, col - line.columnLength())));
  }

  private void add(String line) {
    add(new AttributedStringBuilder().append(line));
  }

  private void add(AttributedStringBuilder line) {
    lines.add(line.columnSubSequence(0, width));
  }
}
