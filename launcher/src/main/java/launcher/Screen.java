// 用 TamboUI 组合工作台。可点击的内容直接绑定动作，控件随终端大小重新排版。
// 表单跟随当前字段，日志单独翻页。换行只影响显示，复制仍取原文。
package launcher;

import static dev.tamboui.toolkit.Toolkit.column;
import static dev.tamboui.toolkit.Toolkit.richTextArea;
import static dev.tamboui.toolkit.Toolkit.row;
import static dev.tamboui.toolkit.Toolkit.spacer;
import static dev.tamboui.toolkit.Toolkit.text;

import dev.tamboui.layout.Rect;
import dev.tamboui.style.Overflow;
import dev.tamboui.style.Style;
import dev.tamboui.text.CharWidth;
import dev.tamboui.text.Line;
import dev.tamboui.text.Text;
import dev.tamboui.toolkit.element.Element;
import dev.tamboui.toolkit.elements.Column;
import dev.tamboui.toolkit.elements.RichTextAreaElement;
import dev.tamboui.toolkit.elements.TextElement;
import dev.tamboui.toolkit.event.EventResult;
import dev.tamboui.tui.event.KeyCode;
import dev.tamboui.widgets.input.TextAreaState;
import java.util.ArrayList;
import java.util.List;
import launcher.Launcher.Page;
import launcher.Launcher.Row;

final class Screen {
  private static final Style SELECTED = Style.EMPTY.reversed().bold();
  private static final Style ACCENT = Style.EMPTY.cyan().bold();

  private final Launcher app;
  private final RichTextAreaElement output = richTextArea().focusable(false);
  private List<String> lastLog = List.of();
  private int width;
  boolean tooSmall;
  boolean open;

  Screen(Launcher app) {
    this.app = app;
  }

  void toggleLog() {
    open = !open;
    scrollLogToBottom();
  }

  void scrollLogToBottom() {
    output.state().scrollToBottom();
  }

  void scroll(KeyCode key) {
    if (!open) {
      return;
    }
    switch (key) {
      case PAGE_UP -> output.state().pageUp();
      case PAGE_DOWN -> output.state().pageDown();
    }
  }

  Element draw(Rect area, String status) {
    tooSmall = area.width() < 44 || area.height() < 12;
    if (tooSmall) {
      return text("请放大终端至 44 列、12 行");
    }
    width = area.width() - 1;
    boolean sidebar = width >= 72 && area.height() >= 18;
    String divider = "─".repeat(width);
    var title =
        row(text(" >_ ").style(ACCENT), text("frc-2027  ").bold(), text(divider).fill(), spacer(1));
    var page = column(title.length(1));
    // 标题、分隔线、状态和提示共占六行。窄屏的导航再占一行。
    int room = area.height() - 6;
    if (!sidebar) {
      page.add(row(tab(Page.SIM), tab(Page.ROBOT), tab(Page.CHECK)).length(1));
      room--;
    }
    int logHeight = 0;
    if (open) {
      logHeight = Math.min(12, area.height() / 3);
      logHeight = Math.min(logHeight, room - 3);
    }
    page.add(body(room - logHeight, sidebar));
    String label = open ? " ▾ Gradle 输出  L " : " ▸ Gradle 输出  L ";
    page.add(
        text(divider),
        row(link(label, this::toggleLog).bold(), text("  " + status).fill()).length(1));
    if (open) {
      page.add(logs(logHeight));
    }
    page.add(text(divider), text(help()), text(detail()));
    return page;
  }

  private Element body(int height, boolean sidebar) {
    if (!sidebar) {
      return form(height, width).length(height);
    }
    var menu =
        column(spacer(1), tab(Page.SIM), spacer(1), tab(Page.ROBOT), spacer(1), tab(Page.CHECK));
    var divider = text("│ \n".repeat(height)).length(2);
    return row(menu.length(18), divider, form(height, width - 20).fill()).length(height);
  }

  private String help() {
    if (app.edit != null) {
      return hint(" 输入数值    Enter 完成    Esc 取消    Ctrl+U 清空", " Enter 完成   Esc 取消   Ctrl+U 清空");
    }
    if (app.simulating() && width >= 55) {
      return " Enter 停止仿真    L 收放输出";
    }
    if (app.running()) {
      return " L 收放输出";
    }
    return hint(" ↑↓ 移动   ←→ 选择   Enter 确定   Q 退出   R 重读工程", " ↑↓ 移动  ←→ 选  Enter 确定  Q 退  R 重读");
  }

  private String hint(String wide, String narrow) {
    if (width < 55) {
      return narrow;
    }
    return wide;
  }

  private String detail() {
    if (open) {
      var scroll = output.state();
      int total = scroll.contentHeight();
      int end = Math.min(total, scroll.scrollRow() + scroll.viewportHeight());
      return " PgUp/PgDn 翻页    C 复制    " + end + " / " + total;
    }
    if (app.focus.numeric() && app.edit == null) {
      return " 直接键入替换数值，回车编辑原值";
    }
    return "";
  }

  private Element tab(Page page) {
    String title = " " + (page.ordinal() + 1) + " " + page.title + " ";
    var style = page == app.page ? SELECTED : Style.EMPTY;
    return row(spacer(1), option(title, () -> app.switchPage(page)).style(style));
  }

  private Column form(int height, int available) {
    var rows = app.rows();
    int centeredStart = rows.indexOf(app.focus) - height / 2;
    int lastStart = Math.max(0, rows.size() - height);
    int first = Math.clamp(centeredStart, 0, lastStart);
    var form = column();
    if (height > rows.size()) {
      form.add(spacer(1));
    }
    boolean spaced = height >= rows.size() * 2 + 1;
    for (var item : rows.subList(first, Math.min(first + height, rows.size()))) {
      form.add(field(item, available));
      if (spaced) {
        form.add(spacer(1));
      }
    }
    return form;
  }

  private Element field(Row item, int available) {
    var style = Style.EMPTY;
    String marker = "   ";
    if (item == app.focus) {
      style = ACCENT;
      marker = " > ";
    }
    var line = row(text(marker).style(style)).length(1);
    if (item == Row.ACTION) {
      return line.add(action());
    }
    if (item == Row.ADVANCED) {
      return line.add(option(advancedTitle(), () -> app.activate(item)).bold());
    }
    if (item == Row.RESET) {
      return line.add(option(item.label, () -> app.activate(item)).bold());
    }
    int labelWidth = Math.max(12, CharWidth.of(item.label) + 1);
    line.add(text(item.label).style(style).length(labelWidth));
    if (item.numeric()) {
      return line.add(number(item, style));
    }
    return line.add(choices(item, available - 3 - labelWidth));
  }

  private Element action() {
    String label = app.page.action;
    if (app.simulating()) {
      label = "停止仿真";
    } else if (app.fullBuild()) {
      label = "开始构建";
    }
    String title = "  " + label + "  ";
    if (locked() && !app.simulating()) {
      return text(title).dim();
    }
    return link(title, () -> app.activate(Row.ACTION)).style(SELECTED);
  }

  private String advancedTitle() {
    String arrow = app.expanded ? "▾ " : "▸ ";
    String title = arrow + Row.ADVANCED.label;
    int count = app.overrides().size();
    if (count > 0) {
      title += "  " + count + " 项已修改";
    }
    return title;
  }

  private Element number(Row item, Style style) {
    if (item == app.focus && app.edit != null) {
      var input = new StringBuilder(app.edit.text()).insert(app.edit.cursorPosition(), '▏');
      return text(" " + input + " ").style(SELECTED.underlined());
    }
    String value = app.value(item);
    if (value.isEmpty()) {
      value =
          switch (item) {
            case X, Y, YAW -> "输入数值";
            default -> "默认";
          };
    }
    return option(" " + value + " ", () -> app.activate(item)).style(style.underlined());
  }

  private Element choices(Row item, int available) {
    var choices = app.choices(item);
    if (choices.isEmpty()) {
      return text(" …");
    }
    String current = app.value(item);
    int needed = choices.stream().mapToInt(choice -> CharWidth.of(label(choice)) + 2).sum();
    if (needed > available) {
      Runnable next = () -> app.cycle(item, 1);
      return row(
          option(" ‹ ", () -> app.cycle(item, -1)).style(ACCENT),
          option(" " + label(current) + " ", next).underlined(),
          option(" › ", next).style(ACCENT));
    }
    var selected = app.focus == item ? SELECTED : Style.EMPTY.bold().underlined();
    var buttons = row();
    for (var choice : choices) {
      var style = choice.equals(current) ? selected : Style.EMPTY;
      buttons.add(option(" " + label(choice) + " ", () -> app.select(item, choice)).style(style));
    }
    return buttons;
  }

  private static String label(String id) {
    return switch (id) {
      case "" -> "默认";
      case "gui" -> "SimGUI";
      case "ds" -> "FIRST Driver Station";
      case "practice" -> "综合训练场";
      case "field" -> "场地默认";
      case "custom" -> "自定义";
      case "agm" -> "AGM";
      case "wpilib" -> "WPILib";
      case "true" -> "开启";
      case "false" -> "关闭";
      case ":compileJava" -> "快速编译";
      case "build" -> "构建与测试";
      default -> id;
    };
  }

  private boolean locked() {
    return app.running() || app.edit != null;
  }

  private TextElement option(String title, Runnable select) {
    if (locked()) {
      return text(title);
    }
    return link(title, select);
  }

  private static TextElement link(String title, Runnable click) {
    return text(title)
        .onMouseEvent(
            event -> {
              if (!event.isPress() || !event.isLeftButton()) {
                return EventResult.UNHANDLED;
              }
              click.run();
              return EventResult.HANDLED;
            });
  }

  private Element logs(int height) {
    var scroll = output.state();
    boolean follow = !scroll.canScrollDown();
    var lines = app.log();
    int columns = width - 2;
    if (scroll.viewportWidth() != columns || !lines.equals(lastLog)) {
      var wrapped = wrap(lines, columns);
      output.text(wrapped);
      scroll.setContentHeight(wrapped.height());
      lastLog = lines;
    }
    scroll.setViewportHeight(height);
    if (follow) {
      scroll.scrollToBottom();
    }
    return row(spacer(1), output.fill(), spacer(2)).length(height);
  }

  // RichTextArea 先分页再折行。先按终端列宽折好，长命令的后半段也能翻到。
  private static Text wrap(List<String> lines, int columns) {
    var input = new TextAreaState(String.join("\n", lines));
    var rows = new ArrayList<Line>();
    for (var part : input.computeDisplayRows(columns, Overflow.WRAP_WORD)) {
      var line = lines.get(part.logicalRow());
      rows.add(Line.from(line.substring(part.startCol(), part.endCol())));
    }
    return Text.from(rows);
  }
}
