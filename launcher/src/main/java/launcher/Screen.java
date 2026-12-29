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
  private List<AttributedString> previous = List.of();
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
    if (open) {
      int step = Math.max(1, logHeight - 1);
      logEnd = Math.max(logHeight, Math.min(totalLines, logEnd) - step * direction);
    }
  }

  boolean tooSmall() {
    return terminal.getRows() < 12 || terminal.getColumns() < 44;
  }

  void draw(Launcher app, Gradle job) {
    var size = terminal.getSize();
    int height = Math.max(1, size.getRows());
    width = Math.max(1, size.getColumns() - 1);
    lines.clear();
    targets.clear();
    locked = job.busy() || app.edit != null;
    if (tooSmall()) {
      add("请放大终端至 44 列、12 行");
    } else {
      boolean sidebar = width >= 72 && height >= 18;
      var header =
          new AttributedStringBuilder().append(" >_ ", ACCENT).append("frc-2027  ", PLAIN.bold());
      header.append("─".repeat(width - header.columnLength()));
      add(header);
      if (!sidebar) {
        var nav = new AttributedStringBuilder();
        for (Page page : Page.values()) {
          tab(nav, app, page);
        }
        add(nav);
      }
      logHeight = 0;
      if (open) {
        logHeight = Math.min(Math.min(12, height / 3), height - lines.size() - 8);
      }
      int room = height - lines.size() - logHeight - 5;
      form(app, job, room, sidebar);
      add("─".repeat(width));
      var summary = new AttributedStringBuilder();
      String label = " ▸ Gradle 输出  L ";
      if (open) {
        label = " ▾ Gradle 输出  L ";
      }
      link(summary, label, PLAIN.bold(), this::toggleLog);
      String message = job.status();
      if (app.previewing) {
        message = "";
      }
      if (!app.message.isEmpty() && !job.busy()) {
        message = app.message;
      } else if (app.previewing && app.project != null) {
        if (app.page == Page.ROBOT && !app.project.canDeploy()) {
          message = "请核对 SystemCore 目标、队号及调试设置";
        } else if (app.page == Page.SIM && !app.project.overrides().isEmpty()) {
          message = "工程已设置 " + String.join(", ", app.project.overrides().keySet());
        }
      }
      summary.append("  " + message);
      add(summary);
      if (open) {
        logs(app.log());
      }
      add("─".repeat(width));
      help(app, job);
    }
    display.resize(size);
    if (!lines.equals(previous)) {
      display.update(lines, -1);
      previous = List.copyOf(lines);
    }
  }

  private void help(Launcher app, Gradle job) {
    if (width < 55) {
      if (app.edit != null) {
        add(" Enter 完成   Esc 取消   Ctrl+U 清空");
      } else if (job.busy()) {
        add(" L 收放输出");
      } else {
        add(" ↑↓ 移动  ←→ 选  Enter 确定  Q 退  R 重读");
      }
    } else if (app.edit != null) {
      add(" 输入数值    Enter 完成    Esc 取消    Ctrl+U 清空");
    } else if (job.busy()) {
      if (job.task == Task.SIM) {
        add(" Enter 停止仿真    L 收放输出");
      } else {
        add(" L 收放输出");
      }
    } else {
      add(" ↑↓ 移动   ←→ 选择   Enter 确定   Q 退出   R 重读工程");
    }
    if (open) {
      add(" PgUp/PgDn 翻页    C 复制    " + Math.min(logEnd, totalLines) + " / " + totalLines);
    } else if (app.focus.numeric() && app.edit == null) {
      add(" 直接键入替换数值，回车编辑原值");
    } else {
      add("");
    }
  }

  private void form(Launcher app, Gradle job, int room, boolean sidebar) {
    var rows = app.rows();
    int offset = Math.max(0, Math.min(rows.indexOf(app.focus) - room / 2, rows.size() - room));
    int gap = 1;
    if (room >= rows.size() * 2 + 1) {
      gap = 2;
    }
    int top = 0;
    if (rows.size() < room) {
      top = 1;
    }
    for (int i = 0; i < room; i++) {
      var line = new AttributedStringBuilder();
      if (sidebar) {
        if (i == 1 || i == 3 || i == 5) {
          tab(line, app, Page.values()[i / 2]);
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
    var style = PLAIN;
    if (page == app.page) {
      style = SELECTED;
    }
    String title = " " + (page.ordinal() + 1) + " " + page.title + " ";
    line.append(" ");
    if (locked) {
      line.append(title, style);
    } else {
      link(line, title, style, () -> app.page(page));
    }
  }

  private void field(AttributedStringBuilder line, Launcher app, Gradle job, Row row) {
    boolean focused = row == app.focus;
    if (focused) {
      line.append(" > ", ACCENT);
    } else {
      line.append("   ");
    }
    int start = line.columnLength();
    if (row == Row.ACTION) {
      if (app.edit != null || (locked && job.task != Task.SIM)) {
        line.append("  " + app.action() + "  ", PLAIN.faint());
      } else {
        link(line, "  " + app.action() + "  ", SELECTED, () -> app.activate(row));
      }
      return;
    }
    if (row == Row.ADVANCED || row == Row.RESET) {
      String label = row.label;
      if (row == Row.ADVANCED) {
        String mark = "▸ ";
        if (app.expanded) {
          mark = "▾ ";
        }
        label = mark + label;
        int count = app.overrides().size();
        if (count > 0) {
          label += "  " + count + " 项已修改";
        }
      }
      option(line, label, PLAIN.bold(), () -> app.activate(row));
      return;
    }
    var style = PLAIN;
    if (focused) {
      style = ACCENT;
    }
    line.append(row.label, style);
    pad(line, start + 12);
    if (row.numeric()) {
      String text = app.value(row);
      if (focused && app.edit != null) {
        text = app.edit + "▏";
        style = SELECTED;
      } else if (text.isEmpty()) {
        text = "默认";
        if (row == Row.X || row == Row.Y || row == Row.YAW) {
          text = "输入数值";
        }
      }
      option(line, " " + text + " ", style.underline(), () -> app.activate(row));
      return;
    }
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
    for (var choice : choices) {
      style = PLAIN;
      if (current.equals(choice)) {
        style = PLAIN.bold().underline();
        if (focused) {
          style = SELECTED;
        }
      }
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
    for (String line : output) {
      if (line.startsWith("$ ")) {
        // 按参数换行，保留原始命令供复制。
        var command = new AttributedStringBuilder();
        for (var token : line.split(" ")) {
          if (command.columnLength() + token.length() + 1 > width - 2) {
            wrapped.addAll(command.columnSplitLength(width - 2));
            command = new AttributedStringBuilder();
          }
          command.append(token).append(" ");
        }
        wrapped.addAll(command.columnSplitLength(width - 2));
      } else {
        wrapped.addAll(new AttributedString(line).columnSplitLength(width - 2));
      }
    }
    totalLines = wrapped.size();
    if (logEnd >= totalLines) {
      follow();
    }
    int end = Math.min(totalLines, logEnd);
    int start = Math.max(0, end - logHeight);
    for (int i = 0; i < logHeight; i++) {
      if (start + i < end) {
        add(" " + wrapped.get(start + i));
      } else {
        add("");
      }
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
