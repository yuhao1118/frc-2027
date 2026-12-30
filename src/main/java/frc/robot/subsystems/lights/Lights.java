// 按分区、优先级和有效期管理灯效任务，定期输出当前效果。
// 任务生命周期独立于机构资源，模式切换会释放临时效果。
package frc.robot.subsystems.lights;

import frc.robot.subsystems.lights.LightsConfig.Region;
import java.util.*;
import java.util.function.*;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;

/** 分区逐一选优；同优先级按来源名排序，任务靠有效期占用而非调度器资源。25 Hz 渲染。 */
public final class Lights implements AutoCloseable {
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

  /** 每次提交都有独立的租期和动画起点。旧句柄关闭时不能删除同名的新任务。 */
  public final class Handle implements AutoCloseable {
    private final Task task;
    private double expires;
    private LightEffect lastEffect;
    private double changedAt;
    private boolean closed;

    private Handle(Task task, double now) {
      this.task = task;
      expires = now + task.leaseSeconds();
      changedAt = now;
    }

    public void renew() {
      if (!closed) {
        expires = clock.getAsDouble() + task.leaseSeconds();
      }
    }

    @Override
    public void close() {
      if (!closed) {
        tasks.remove(task.source(), this);
        closed = true;
      }
    }
  }

  private record ResolvedTask(Handle handle, LightEffect effect, double progress) {
    boolean appliesTo(String region) {
      var regions = handle.task.regions();
      return regions.isEmpty() || regions.contains(region);
    }
  }

  private final LightsIO io;
  private final LightsConfig config;
  private final DoubleSupplier clock;
  private final Map<String, Handle> tasks = new TreeMap<>();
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
      BooleanSupplier poseHealthy,
      BooleanSupplier posePrecise) {
    addPersistent(
        "base-alliance", BASE, TaskKind.STATIC, () -> allianceColorEffect(alliance.get()));
    addPersistent(
        "health-fault",
        FAULT,
        TaskKind.STATE,
        () -> {
          if (poseHealthy.getAsBoolean()) {
            return null;
          }
          return LightEffect.blink(LightColor.FAULT, .3);
        });
    addPersistent(
        "health-warning",
        WARNING,
        TaskKind.STATE,
        () -> {
          if (poseHealthy.getAsBoolean() && !posePrecise.getAsBoolean()) {
            return LightEffect.blink(LightColor.WARNING, 1);
          }
          return null;
        });
  }

  private void addPersistent(
      String source, int priority, TaskKind kind, Supplier<LightEffect> effect) {
    var task = new Task(source, Set.of(), priority, kind, effect, () -> 0, .1, true);
    persistentHandles.add(submit(task));
  }

  private static LightEffect allianceColorEffect(Optional<Alliance> alliance) {
    if (alliance.isEmpty()) {
      return LightEffect.solid(LightColor.WHITE);
    }
    if (alliance.get() == Alliance.RED) {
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
    return Task.state(
        source,
        ACTION,
        () -> {
          if (atGoal.getAsBoolean()) {
            return LightEffect.solid(LightColor.READY);
          }
          return LightEffect.chase(LightColor.AIM);
        });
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

    var handle = new Handle(task, clock.getAsDouble());
    tasks.put(task.source(), handle);
    return handle;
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
      var winner = selectWinner(region.name(), snapshots);
      renderRegion(region, winner, now);
    }

    Logger.recordOutput("Lights/ActiveSources", tasks.keySet().toArray(String[]::new));
  }

  private List<ResolvedTask> sampleTasks(double now) {
    var snapshots = new ArrayList<ResolvedTask>();

    for (var handle : tasks.values()) {
      if (handle.expires < now) {
        continue;
      }

      var effect = handle.task.effect().get();

      if (effect == null) {
        continue; // null 表示任务未激活，只在这里处理。
      }

      snapshots.add(new ResolvedTask(handle, effect, handle.task.progress().getAsDouble()));
    }

    return snapshots;
  }

  private Optional<ResolvedTask> selectWinner(String region, List<ResolvedTask> snapshots) {
    return snapshots.stream()
        .filter(task -> task.appliesTo(region))
        .min(
            Comparator.<ResolvedTask>comparingInt(task -> -task.handle.task.priority())
                .thenComparing(task -> task.handle.task.source()));
  }

  private void renderRegion(Region region, Optional<ResolvedTask> winner, double now) {
    String source = "";
    String kind = "NONE";
    LightEffect effect;
    double progress = 0;
    double time = now;

    if (winner.isPresent()) {
      var selected = winner.get();
      var handle = selected.handle;
      source = handle.task.source();
      kind = handle.task.kind().name();
      effect = selected.effect;
      progress = selected.progress;

      // 只有实际显示的效果发生变化时，才重新开始计时。
      if (!effect.equals(handle.lastEffect)) {
        handle.lastEffect = effect;
        handle.changedAt = now;
      }
      time = now - handle.changedAt;
    } else {
      effect = LightEffect.solid(LightColor.BLACK);
    }

    var pixels = effect.pixels(region.count(), region.reversed(), time, progress);
    io.render(region, effect, pixels, time);
    String key = "Lights/Regions/" + region.name();
    Logger.recordOutput(key + "/Source", source);
    Logger.recordOutput(key + "/TaskKind", kind);
    Logger.recordOutput(key + "/Effect", effect.toString());
    Logger.recordOutput(key + "/Progress", progress);
    Logger.recordOutput(key + "/Pixels", pixels);
  }

  public void modeChanged() {
    tasks.values().removeIf(e -> !e.task.persistent());
    lastRender = Double.NEGATIVE_INFINITY;
  }

  public String winner(String region) {
    // 查询当前任务而不是上次渲染结果；选优规则与 render 共用。
    return selectWinner(region, sampleTasks(clock.getAsDouble()))
        .map(task -> task.handle.task.source())
        .orElse("");
  }

  @Override
  public void close() {
    tasks.clear();
    io.close();
  }
}
