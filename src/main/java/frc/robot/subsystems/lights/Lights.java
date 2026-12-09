// 按分区、优先级和有效期管理灯效任务，定期输出当前效果。
// 任务生命周期独立于机构资源，模式切换会释放临时效果。
package frc.robot.subsystems.lights;

import frc.robot.subsystems.lights.LightsConfig.Region;
import java.util.*;
import java.util.function.*;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;

/** 分区逐一选优；同优先级按来源名排序，任务靠有效期占用而非调度器资源。25 Hz 渲染。 */
public final class Lights extends SubsystemBase implements AutoCloseable {
  public enum TaskKind {
    STATIC,
    STATE,
    PROGRESS
  }

  public static final int BASE = 0;

  public static final int READY = 20;

  public static final int ACTION = 40;

  public static final int WARNING = 80;

  public static final int FAULT = 100;

  public record Task(
      String source,
      Set<String> regions,
      int priority,
      TaskKind kind,
      Supplier<LightEffect> effect,
      DoubleSupplier progress,
      double leaseSeconds,
      boolean persistent) {
    public Task {
      regions = Set.copyOf(regions);
    }

    public static Task state(String source, int priority, Supplier<LightEffect> effect) {
      return new Task(source, Set.of(), priority, TaskKind.STATE, effect, () -> 0, .1, false);
    }
  }

  private static final class Entry {
    final Task task;
    double expires;
    LightEffect effect;
    double changedAt;

    Entry(Task task, double now) {
      this.task = task;
      expires = now + task.leaseSeconds();
      changedAt = now;
    }
  }

  private record ResolvedTask(Entry entry, LightEffect effect, double progress) {
    boolean appliesTo(String region) {
      var regions = entry.task.regions();
      return regions.isEmpty() || regions.contains(region);
    }
  }

  private record RegionRender(
      String source, String taskKind, LightEffect effect, double progress, double time) {
    static RegionRender idle(double now) {
      return new RegionRender("", "NONE", LightEffect.solid(LightColor.BLACK), 0, now);
    }
  }

  public final class Handle implements AutoCloseable {
    private final Entry entry;
    private boolean closed;

    private Handle(Entry entry) {
      this.entry = entry;
    }

    public void renew() {
      if (!closed) {
        entry.expires = clock.getAsDouble() + entry.task.leaseSeconds();
      }
    }

    @Override
    public void close() {
      if (!closed) {
        tasks.remove(entry.task.source(), entry);
      }
      closed = true;
    }
  }

  private final LightsIO io;
  private final LightsConfig config;
  private final DoubleSupplier clock;
  private final Map<String, Entry> tasks = new TreeMap<>();
  private final List<Handle> persistentHandles = new ArrayList<>();
  private final LightsIOInputsAutoLogged inputs = new LightsIOInputsAutoLogged();
  private double lastRender = Double.NEGATIVE_INFINITY;

  public Lights(LightsIO io, LightsConfig config, DoubleSupplier clock) {
    this.io = io;
    this.config = config;
    this.clock = clock;
  }

  /**
   * 安装常驻语义效果：联盟基础色、定位故障与定位不精确警告。
   *
   * <p>联盟与定位健康通过供应者注入，Lights 不持有 Drive 或容器引用；持久任务在每次渲染前续租。
   */
  public void installPersistent(
      Supplier<Optional<Alliance>> alliance,
      BooleanSupplier localizationHealthy,
      BooleanSupplier localizationPrecise) {
    // 基础联盟色先提交，健康任务再按优先级覆盖相同分区。
    persistentHandles.add(
        submit(
            new Lights.Task(
                "base-alliance",
                Set.of(),
                Lights.BASE,
                Lights.TaskKind.STATIC,
                () -> allianceColorEffect(alliance),
                () -> 0,
                .1,
                true)));
    persistentHandles.add(
        submit(
            new Lights.Task(
                "health-fault",
                Set.of(),
                Lights.FAULT,
                Lights.TaskKind.STATE,
                () -> faultEffect(localizationHealthy),
                () -> 0,
                .1,
                true)));
    persistentHandles.add(
        submit(
            new Lights.Task(
                "health-warning",
                Set.of(),
                Lights.WARNING,
                Lights.TaskKind.STATE,
                () -> warningEffect(localizationHealthy, localizationPrecise),
                () -> 0,
                .1,
                true)));
  }

  // 联盟已知显红/蓝，未知显白。
  private static LightEffect allianceColorEffect(Supplier<Optional<Alliance>> alliance) {
    var known = alliance.get();
    if (known.isEmpty()) {
      return LightEffect.solid(LightColor.WHITE);
    }
    if (known.get() == Alliance.RED) {
      return LightEffect.solid(LightColor.RED);
    }
    return LightEffect.solid(LightColor.BLUE);
  }

  /** 朝向辅助灯效任务：持续显 AIM 追逐，提示辅助进行中。 */
  public Task headingAssistTask(String source) {
    return Task.state(source, ACTION, () -> LightEffect.chase(LightColor.AIM));
  }

  /** 对位辅助灯效任务：到位显 READY 实色，未到位显 AIM 追逐；到位由命令判断传入。 */
  public Task alignAssistTask(String source, BooleanSupplier atGoal) {
    return Task.state(source, ACTION, () -> alignEffect(atGoal));
  }

  // 对位到位显 READY，未到位显 AIM 追逐。
  private static LightEffect alignEffect(BooleanSupplier atGoal) {
    if (atGoal.getAsBoolean()) {
      return LightEffect.solid(LightColor.READY);
    }
    return LightEffect.chase(LightColor.AIM);
  }

  // 定位不健康时显故障闪；健康时返回 null 让更低优先级任务显色。
  private static LightEffect faultEffect(BooleanSupplier healthy) {
    if (!healthy.getAsBoolean()) {
      return LightEffect.blink(LightColor.FAULT, .3);
    }
    return null;
  }

  // 健康但不精确时显警告闪；精确或故障时返回 null。
  private static LightEffect warningEffect(BooleanSupplier healthy, BooleanSupplier precise) {
    if (healthy.getAsBoolean() && !precise.getAsBoolean()) {
      return LightEffect.blink(LightColor.WARNING, 1);
    }
    return null;
  }

  public Handle submit(Task task) {
    if (tasks.containsKey(task.source())) {
      throw new IllegalArgumentException("Duplicate source " + task.source());
    }
    for (var name : task.regions()) {
      if (config.regions().stream().noneMatch(r -> r.name().equals(name))) {
        throw new IllegalArgumentException("Unknown LED region " + name);
      }
    }
    var entry = new Entry(task, clock.getAsDouble());
    tasks.put(task.source(), entry);
    return new Handle(entry);
  }

  public void readInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Lights/Inputs", inputs);
  }

  public void render() {
    double now = clock.getAsDouble();
    // 持久任务（联盟色/健康）每周期续租，跨禁用持续；其余任务靠租期。
    for (var handle : persistentHandles) {
      handle.renew();
    }
    if (now - lastRender < .04 - 1e-9 && !inputs.reset) {
      return;
    }
    lastRender = now;
    tasks.values().removeIf(e -> e.expires < now);
    // 本周期只读取一次 supplier，所有分区使用相同快照。
    var snapshots = sampleTasks(now);
    for (var region : config.regions()) {
      var render =
          selectWinner(region.name(), snapshots)
              .map(task -> resolveRender(task, now))
              .orElseGet(() -> RegionRender.idle(now));
      renderRegion(region, render);
    }
    Logger.recordOutput("Lights/ActiveSources", tasks.keySet().toArray(String[]::new));
  }

  private List<ResolvedTask> sampleTasks(double now) {
    var snapshots = new ArrayList<ResolvedTask>();
    for (var entry : tasks.values()) {
      if (entry.expires < now) {
        continue;
      }
      var effect = entry.task.effect().get();
      if (effect == null) {
        continue; // null 表示任务未激活，只在这里处理。
      }
      snapshots.add(new ResolvedTask(entry, effect, entry.task.progress().getAsDouble()));
    }
    return snapshots;
  }

  private Optional<ResolvedTask> selectWinner(String region, List<ResolvedTask> snapshots) {
    return snapshots.stream()
        .filter(task -> task.appliesTo(region))
        .min(
            Comparator.<ResolvedTask>comparingInt(task -> -task.entry.task.priority())
                .thenComparing(task -> task.entry.task.source()));
  }

  private RegionRender resolveRender(ResolvedTask task, double now) {
    var entry = task.entry;
    if (!task.effect.equals(entry.effect)) {
      entry.effect = task.effect;
      entry.changedAt = now;
    }
    return new RegionRender(
        entry.task.source(),
        entry.task.kind().name(),
        task.effect,
        task.progress,
        now - entry.changedAt);
  }

  private void renderRegion(Region region, RegionRender render) {
    var pixels =
        render.effect.pixels(region.count(), region.reversed(), render.time, render.progress);
    io.render(region, render.effect, pixels, render.time);
    String key = "Lights/Regions/" + region.name();
    Logger.recordOutput(key + "/Source", render.source);
    Logger.recordOutput(key + "/TaskKind", render.taskKind);
    Logger.recordOutput(key + "/Effect", render.effect.toString());
    Logger.recordOutput(key + "/Progress", render.progress);
    Logger.recordOutput(key + "/Pixels", pixels);
  }

  public void modeChanged() {
    tasks.values().removeIf(e -> !e.task.persistent());
    lastRender = Double.NEGATIVE_INFINITY;
  }

  public String winner(String region) {
    // 查询当前任务而不是上次渲染结果；选优规则与 render 共用。
    return selectWinner(region, sampleTasks(clock.getAsDouble()))
        .map(task -> task.entry.task.source())
        .orElse("");
  }

  @Override
  public void close() {
    tasks.clear();
    io.close();
    CommandScheduler.getInstance().unregisterSubsystem(this);
  }
}
