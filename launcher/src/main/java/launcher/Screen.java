// 按终端列宽排版任务和日志，选项过多时让焦点留在可见区域。
// 点击区域跟随本次绘制，鼠标与键盘使用相同的选项和动作。
package launcher;

import java.util.ArrayList;
import java.util.List;
import launcher.Launcher.Page;
import launcher.Launcher.Row;
import org.jline.terminal.Size;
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
  private Size lastSize;
  private String lastStatus;
  private long lastOutputVersion;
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

  void invalidate() {
    lastSize = null;
  }

  void refresh(Launcher app, String status, long outputVersion) {
    var size = terminal.getSize();
    boolean logChanged = open && outputVersion != lastOutputVersion;
    if (size.equals(lastSize) && status.equals(lastStatus) && !logChanged) {
      return;
    }
    lastSize = size;
    lastStatus = status;
    lastOutputVersion = outputVersion;

    width = Math.max(1, size.getColumns() - 1);
    locked = app.running() || app.edit != null;
    lines.clear();
    targets.clear();
    if (tooSmall()) {
      add("请放大终端至 44 列、12 行");
    } else {
      draw(app, size.getRows(), status);
    }
    display.resize(size);
    display.update(lines, -1);
  }

  private void draw(Launcher app, int height, String status) {
    boolean sidebar = width >= 72 && height >= 18;
    header(app, sidebar);

    // 两条分隔线、状态栏和两行按键提示占五行，展开日志时给表单留三行。
    int room = height - lines.size() - 5;
    logHeight = open ? Math.min(Math.min(12, height / 3), room - 3) : 0;
    form(app, room - logHeight, sidebar);
    output(app, status);
    help(app);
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

  private void output(Launcher app, String status) {
    String divider = "─".repeat(width);
    add(divider);
    var summary = new AttributedStringBuilder();
    String label = open ? " ▾ Gradle 输出  L " : " ▸ Gradle 输出  L ";
    link(summary, label, PLAIN.bold(), this::toggleLog);
    add(summary.append("  ").append(status));
    if (open) {
      logs(app.log());
    }
    add(divider);
  }

  private void help(Launcher app) {
    if (app.edit != null) {
      hint(" 输入数值    Enter 完成    Esc 取消    Ctrl+U 清空", " Enter 完成   Esc 取消   Ctrl+U 清空");
    } else if (app.simulating()) {
      hint(" Enter 停止仿真    L 收放输出", " L 收放输出");
    } else if (app.running()) {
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

  private void form(Launcher app, int room, boolean sidebar) {
    var rows = app.rows();
    int lastStart = Math.max(0, rows.size() - room);
    int nextRow = Math.clamp(rows.indexOf(app.focus) - room / 2, 0, lastStart);
    int spacing = room >= rows.size() * 2 + 1 ? 2 : 1;
    int nextLine = rows.size() < room ? 1 : 0;
    for (int y = 0; y < room; y++) {
      var line = new AttributedStringBuilder();
      if (sidebar) {
        sidebar(line, app, y);
      }
      if (y == nextLine && nextRow < rows.size()) {
        field(line, app, rows.get(nextRow));
        nextRow++;
        nextLine += spacing;
      }
      add(line);
    }
  }

  private void sidebar(AttributedStringBuilder line, Launcher app, int y) {
    var pages = Page.values();
    if (y % 2 == 1 && y / 2 < pages.length) {
      tab(line, app, pages[y / 2]);
    }
    pad(line, 18);
    line.append("│ ");
  }

  private void tab(AttributedStringBuilder line, Launcher app, Page page) {
    var style = page == app.page ? SELECTED : PLAIN;
    String title = " " + (page.ordinal() + 1) + " " + page.title + " ";
    line.append(" ");
    option(line, title, style, () -> app.page(page));
  }

  private void field(AttributedStringBuilder line, Launcher app, Row row) {
    boolean focused = row == app.focus;
    var style = focused ? ACCENT : PLAIN;
    String marker = focused ? " > " : "   ";
    line.append(marker, style);

    if (row == Row.ACTION) {
      action(line, app);
      return;
    }
    if (row == Row.ADVANCED || row == Row.RESET) {
      String title = row == Row.ADVANCED ? advancedTitle(app) : row.label;
      option(line, title, PLAIN.bold(), () -> app.activate(row));
      return;
    }

    int valueColumn = line.columnLength() + 12;
    line.append(row.label, style);
    pad(line, valueColumn);
    if (row.numeric()) {
      number(line, app, row, style);
    } else {
      choices(line, app, row);
    }
  }

  private void action(AttributedStringBuilder line, Launcher app) {
    String title = "  " + app.action() + "  ";
    if (locked && !app.simulating()) {
      line.append(title, PLAIN.faint());
      return;
    }
    link(line, title, SELECTED, () -> app.activate(Row.ACTION));
  }

  private static String advancedTitle(Launcher app) {
    String arrow = app.expanded ? "▾ " : "▸ ";
    String title = arrow + Row.ADVANCED.label;
    int count = app.overrides().size();
    if (count == 0) {
      return title;
    }
    return title + "  " + count + " 项已修改";
  }

  private void number(AttributedStringBuilder line, Launcher app, Row row, AttributedStyle style) {
    String text = app.value(row);
    if (row == app.focus && app.edit != null) {
      text = app.edit + "▏";
      style = SELECTED;
    } else if (text.isEmpty()) {
      text =
          switch (row) {
            case X, Y, YAW -> "输入数值";
            default -> "默认";
          };
    }
    option(line, " " + text + " ", style.underline(), () -> app.activate(row));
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
      Runnable next = () -> app.cycle(row, 1);
      option(line, " ‹ ", ACCENT, () -> app.cycle(row, -1));
      option(line, " " + label(current) + " ", PLAIN.underline(), next);
      option(line, " › ", ACCENT, next);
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
      if (line.startsWith("$ ")) {
        wrapCommand(wrapped, line, columns);
      } else {
        wrapped.addAll(new AttributedString(line).columnSplitLength(columns));
      }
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

  // 只在显示时按参数折行，复制时仍保留原始命令。
  private static void wrapCommand(List<AttributedString> lines, String command, int columns) {
    var line = new AttributedStringBuilder();
    for (var token : command.split(" ")) {
      if (line.columnLength() + token.length() + 1 > columns) {
        lines.addAll(line.columnSplitLength(columns));
        line = new AttributedStringBuilder();
      }
      line.append(token).append(" ");
    }
    lines.addAll(line.columnSplitLength(columns));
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
