// 从本次源日志还原每个周期，保留变化记录的上次值并校验必须字段。
// 按驾驶站的启动和停止信号划分运行区间。预览和上次成功都不能证明当前指令执行过。
package frc.robot.support;

import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonParser;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Predicate;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

public record SimLog(List<Frame> before, List<Frame> active, List<Frame> after) {
  public record Frame(LogTable data) {
    public double time() {
      return data.getTimestampNanos() / 1e9;
    }

    private void require(String key) {
      assertNotNull(data.get(key), "证据缺失 " + key + " @" + time());
    }

    public boolean flag(String key) {
      require(key);
      return data.get(key, false);
    }

    public double number(String key) {
      require(key);
      return data.get(key, Double.NaN);
    }

    public long integer(String key) {
      require(key);
      return data.get(key, Long.MIN_VALUE);
    }

    public double[] numbers(String key) {
      require(key);
      return data.get(key, new double[0]);
    }

    public String[] strings(String key) {
      require(key);
      return data.get(key, new String[0]);
    }

    public String output(String key) {
      return data.get("RealOutputs/" + key, "");
    }

    public boolean event(String command, String type) {
      String key = "RealOutputs/Scheduler/Events";
      require(key);

      for (String text : data.get(key, new String[0])) {
        var e = JsonParser.parseString(text).getAsJsonObject();

        if (e.get("command").getAsString().equals(command)
            && e.get("event").getAsString().equals(type)) {
          return true;
        }
      }

      return false;
    }

    public Pose2d pose(String key) {
      require("RealOutputs/" + key);
      return data.get("RealOutputs/" + key, Pose2d.struct, Pose2d.ZERO);
    }

    public ChassisVelocities velocity(String key) {
      require(key);
      return data.get(key, ChassisVelocities.struct, new ChassisVelocities());
    }

    public double modelSpeed() {
      var v = velocity("RealOutputs/Simulation/TrueVelocity");
      return Math.hypot(v.vx, v.vy);
    }

    public String summary(String... keys) {
      var detail =
          new StringBuilder()
              .append(time())
              .append("s ")
              .append(data.get("DriverStation/OpMode", ""));

      for (String key : keys) {
        detail.append(" ").append(key).append("=").append(output(key));
      }

      return detail.toString();
    }
  }

  public static List<SimLog> read(Path source) throws IOException {
    assertTrue(Files.isRegularFile(source), "缺失本次日志 " + source);
    assertTrue(Files.size(source) > 0, "本次日志为空，请先检查前面的装配和启动错误 " + source);
    var reader = new WPILOGReader(source.toString());
    reader.start();
    var data = new LogTable(0);
    var frames = new ArrayList<Frame>();

    while (reader.updateTable(data)) {
      frames.add(new Frame(LogTable.clone(data)));
    }

    assertFalse(frames.isEmpty(), "日志无完整周期");
    var last = frames.getLast();
    checkSource(last);

    return split(frames);
  }

  private static void checkSource(Frame last) {
    assertEquals("SIM", last.data.get("RealMetadata/RobotMode", ""), "源必须为 SIM");
    assertNull(last.data.get("ReplayMetadata/RobotMode"), "不可使用回放结果");
  }

  private static List<SimLog> split(List<Frame> frames) {
    assertFalse(frames.getFirst().flag("DriverStation/Enabled"), "没有初始禁用段");
    List<SimLog> runs = new ArrayList<>();
    int prep = 0;
    int start = -1;
    int end = -1;

    for (int i = 0; i < frames.size(); i++) {
      if (frames.get(i).flag("DriverStation/Enabled")) {
        if (end >= 0) {
          runs.add(
              new SimLog(
                  frames.subList(prep, start), frames.subList(start, end), frames.subList(end, i)));

          // 两次启动之间的停用记录，既是上一趟的收尾，也是下一趟的准备。两边都要保留。
          prep = end;
          start = -1;
          end = -1;
        }

        if (start < 0) {
          start = i;
        }
      } else if (start >= 0 && end < 0) {
        end = i;
      }
    }

    assertTrue(start >= 0, "日志中没有本次启动信号");
    assertTrue(end >= 0, "证据不完整：缺少禁用边沿");
    runs.add(
        new SimLog(
            frames.subList(prep, start),
            frames.subList(start, end),
            frames.subList(end, frames.size())));
    assertFalse(frames.getLast().flag("DriverStation/DSAttached"), "未断开 DS");

    return runs;
  }

  public void checkMode(String mode, String option) {
    checkMode(mode, option, 4);
  }

  public void checkMode(String mode, String option, long station) {
    System.out.printf(
        "%s %.3f → %.3f s%n", option, active.getFirst().time(), after.getFirst().time());

    for (Frame f : active) {
      assertTrue(f.flag("DriverStation/DSAttached"), "DS 失联 " + f.time());
      assertEquals(mode, f.data.get("DriverStation/RobotMode", ""), "驾驶站模式");
      assertEquals(option, f.data.get("DriverStation/OpMode", ""), "未选中目标 OpMode");
      assertEquals(station, f.data.get("DriverStation/AllianceStation", -1L), "驾驶站站位");
    }
  }

  public static int find(List<Frame> frames, int from, String expected, Predicate<Frame> match) {
    for (int i = from; i < frames.size(); i++) {
      if (match.test(frames.get(i))) {
        return i;
      }
    }

    return fail("未观察到 " + expected + "，末次 " + frames.getLast().summary());
  }
}
