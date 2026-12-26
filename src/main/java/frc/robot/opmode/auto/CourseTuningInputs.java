// 原生 Tunable 只交付完整请求。这里限制日志中的文本长度并记录来源与修订号。
// 回放仅恢复源输入，既不创建发布端，也不生成新身份。
package frc.robot.opmode.auto;

import frc.robot.Constants;
import frc.robot.Constants.Mode;
import java.nio.charset.StandardCharsets;
import java.util.UUID;
import java.util.regex.Pattern;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.system.RobotController;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableConfig;
import org.wpilib.tunable.TunableOption;
import org.wpilib.tunable.TunableRegistry;
import org.wpilib.tunable.Tunables;

final class CourseTuningInputs implements LoggableInputs, AutoCloseable {
  private static final String KEY = "Course/Request";
  static final Pattern ID = Pattern.compile("[0-9a-f]{32}");
  private Tunable<String> channel;
  String mode = "";
  int team;
  String boot = "";
  boolean registered;
  String request = "";
  long revision;
  boolean oversized;
  int length;

  static int team(Mode mode) {
    if (mode == Mode.SIM) return Constants.TEAM_COMBAT_A;
    return RobotController.getTeamNumber();
  }

  void start(Mode source, boolean fullPractice) {
    if (source == Mode.REPLAY) return;
    mode = source.name();
    team = team(source);
    boot = UUID.randomUUID().toString().replace("-", "");
    if (!fullPractice || !supported(mode, team)) return;
    channel = Tunable.createConfig("", TunableConfig.of(TunableOption.ROBUST));
    registered = Tunables.publish(KEY, channel);
    if (registered) capture(channel.get(), TunableRegistry.getTuneRevision(channel));
  }

  static boolean supported(String mode, int team) {
    return team == Constants.TEAM_COMBAT_A && ("COMBAT_A".equals(mode) || "SIM".equals(mode));
  }

  void read() {
    if (channel != null && registered) {
      long current = TunableRegistry.getTuneRevision(channel);
      if (revision != current) capture(channel.get(), current);
    }
    Logger.processInputs("CourseTuning", this);
  }

  void capture(String raw, long revision) {
    this.revision = revision;
    length = raw.length();
    // 超长包只留长度，不为任意大的字符串再分配一份字节数组。
    oversized = length > 160 || raw.getBytes(StandardCharsets.UTF_8).length > 160;
    request = raw;
    if (oversized) request = "";
  }

  @Override
  public void toLog(LogTable table) {
    table.put("Schema", 1);
    table.put("Mode", mode);
    table.put("Team", team);
    table.put("Boot", boot);
    table.put("Registered", registered);
    table.put("Request", request);
    table.put("Revision", revision);
    table.put("Oversized", oversized);
    table.put("Length", length);
  }

  @Override
  public void fromLog(LogTable table) {
    var marker = table.getAll(false).get("/RealMetadata/CourseTuningSchema");
    if (marker == null && table.get("Schema") == null && table.get("Boot") == null) return;
    if ((marker != null && !marker.getString("").equals("1"))
        || table.get("Schema", 0) != 1
        || table.get("Team") == null
        || table.get("Registered") == null
        || table.get("Revision") == null
        || table.get("Request") == null
        || table.get("Oversized") == null
        || table.get("Length") == null) {
      throw new IllegalArgumentException("缺失或未知的 CourseTuning 输入版本");
    }
    String sourceBoot = table.get("Boot", "");
    String sourceMode = table.get("Mode", "");
    int sourceTeam = table.get("Team", 0);
    if (!boot.isEmpty()
        && (!boot.equals(sourceBoot) || !mode.equals(sourceMode) || team != sourceTeam)) {
      throw new IllegalArgumentException("CourseTuning 源身份中途改变");
    }
    mode = sourceMode;
    team = sourceTeam;
    boot = sourceBoot;
    registered = table.get("Registered", false);
    revision = table.get("Revision", 0L);
    request = table.get("Request", "");
    oversized = table.get("Oversized", false);
    length = table.get("Length", -1);
    if (!ID.matcher(boot).matches()
        || !(mode.equals("SIM") || mode.equals("COMBAT_A") || mode.equals("COMBAT_B"))
        || (!oversized && length != request.length())
        || (oversized && !request.isEmpty())) {
      throw new IllegalArgumentException("无法还原 CourseTuning 身份或请求");
    }
  }

  @Override
  public void close() {
    if (channel != null && registered) Tunables.remove(KEY);
    channel = null;
  }
}
