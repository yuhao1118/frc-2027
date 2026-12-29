// 用 TamboUI 组合工作台。可点击的内容直接绑定动作，控件随终端大小重新排版。
// 表单跟随当前字段，日志单独翻页。换行只影响显示，复制仍取原文。
package launcher;

import static dev.tamboui.toolkit.Toolkit.column;
import static dev.tamboui.toolkit.Toolkit.row;
import static dev.tamboui.toolkit.Toolkit.spacer;
import static dev.tamboui.toolkit.Toolkit.text;

import dev.tamboui.layout.Rect;
import dev.tamboui.style.Overflow;
import dev.tamboui.style.Style;
import dev.tamboui.text.CharWidth;
import dev.tamboui.toolkit.element.Element;
import dev.tamboui.toolkit.elements.Column;
import dev.tamboui.toolkit.elements.TextElement;
import dev.tamboui.toolkit.event.EventResult;
import dev.tamboui.widgets.input.TextAreaState;
import java.util.List;
import launcher.Launcher.Page;
import launcher.Launcher.Row;

final class Screen {
  private static final Style SELECTED = Style.EMPTY.reversed().bold();
  private static final Style ACCENT = Style.EMPTY.cyan().bold();

  private final Launcher app;
  private final TextAreaState output = new TextAreaState();
  private List<String> lastLog = List.of();
  private int width;
  boolean tooSmall;
  private int logHeight;
  private int logEnd;
  private int totalLines;
  boolean open;

  Screen(Launcher app) {
    this.app = app;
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
    if (!sidebar) {
      page.add(row(tab(Page.SIM), tab(Page.ROBOT), tab(Page.CHECK)).length(1));
    }

    // 固定行包括标题、两条分隔线、状态栏和两行按键提示。窄屏导航再占一行。
    int room = area.height() - (sidebar ? 6 : 7);
    logHeight = open ? Math.min(Math.min(12, area.height() / 3), room - 3) : 0;
    page.add(body(room - logHeight, sidebar));
    String label = open ? " ▾ Gradle 输出  L " : " ▸ Gradle 输出  L ";
    page.add(
        text(divider),
        row(link(label, this::toggleLog).bold(), text("  " + status).fill()).length(1));
    if (open) {
      page.add(logs().length(logHeight));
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
      return " PgUp/PgDn 翻页    C 复制    " + Math.min(logEnd, totalLines) + " / " + totalLines;
    }
    if (app.focus.numeric() && app.edit == null) {
      return " 直接键入替换数值，回车编辑原值";
    }
    return "";
  }

  private Element tab(Page page) {
    String title = " " + (page.ordinal() + 1) + " " + page.title + " ";
    var style = page == app.page ? SELECTED : Style.EMPTY;
    return row(spacer(1), option(title, () -> app.page(page)).style(style));
  }

  private Column form(int height, int available) {
    var rows = app.rows();
    int first =
        Math.clamp(rows.indexOf(app.focus) - height / 2, 0, Math.max(0, rows.size() - height));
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
    boolean focused = item == app.focus;
    var style = focused ? ACCENT : Style.EMPTY;
    String marker = focused ? " > " : "   ";
    var line = row(text(marker).style(style)).length(1);
    if (item == Row.ACTION) {
      return line.add(action());
    }
    if (item == Row.ADVANCED || item == Row.RESET) {
      String title = item == Row.ADVANCED ? advancedTitle() : item.label;
      return line.add(option(title, () -> app.activate(item)).bold());
    }
    int labelWidth = Math.max(12, CharWidth.of(item.label) + 1);
    line.add(text(item.label).style(style).length(labelWidth));
    if (item.numeric()) {
      return line.add(number(item, style));
    }
    return line.add(choices(item, available - 3 - labelWidth));
  }

  private Element action() {
    String title = "  " + app.action() + "  ";
    if (locked() && !app.simulating()) {
      return text(title).dim();
    }
    return link(title, () -> app.activate(Row.ACTION)).style(SELECTED);
  }

  private String advancedTitle() {
    String arrow = app.expanded ? "▾ " : "▸ ";
    String title = arrow + Row.ADVANCED.label;
    long count = app.advancedCount();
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
    if (id.equals("practice")) {
      return "综合训练场";
    }
    return id;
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

  private Column logs() {
    var lines = app.log();
    if (!lines.equals(lastLog)) {
      output.setText(String.join("\n", lines));
      lastLog = lines;
    }
    var wrapped = output.computeDisplayRows(width - 2, Overflow.WRAP_WORD);
    totalLines = wrapped.size();
    if (logEnd >= totalLines) {
      follow();
    }
    int end = Math.min(totalLines, logEnd);
    var panel = column();
    for (var part : wrapped.subList(Math.max(0, end - logHeight), end)) {
      var line = lines.get(part.logicalRow());
      panel.add(text(" " + line.substring(part.startCol(), part.endCol())));
    }
    return panel;
  }
}
