// 验证分区灯效仲裁、租期、释放及设备恢复后的渲染。
// 模拟 IO 提供像素与动画槽证据，不代表 CANdle 实机动画验收。
package frc.robot.subsystems.lights;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.commands.lights.WithLights;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

class LightsTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
    // 占用机构的命令只能在机器人使能时调度；显式通知框架初始化结束。
    DriverStationBackend.observeUserProgramStarting();
  }

  @Test
  void priorityTiesPartitionsAndExpiredLeaseRestoreBase() {
    // 检查分区覆盖、同优先级排序和过期恢复。
    for (var p : List.of(LightsConfig.combatA())) {
      var time = new AtomicReference<>(0.0);
      var io = new LightsIOSim(p);
      try (var lights = new Lights(io, p, time::get)) {
        var base =
            lights.submit(
                new Lights.Task(
                    "base",
                    Set.of(),
                    0,
                    Lights.TaskKind.STATIC,
                    () -> LightEffect.solid(LightColor.WHITE),
                    () -> 0,
                    10,
                    true));
        var z =
            lights.submit(
                Lights.Task.state("z-action", 40, () -> LightEffect.chase(LightColor.AIM)));
        var a =
            lights.submit(
                Lights.Task.state("a-action", 40, () -> LightEffect.chase(LightColor.PROGRESS)));
        var fault =
            lights.submit(
                new Lights.Task(
                    "fault",
                    Set.of("onboard"),
                    100,
                    Lights.TaskKind.STATE,
                    () -> LightEffect.blink(LightColor.FAULT, .3),
                    () -> 0,
                    .1,
                    false));
        assertEquals("fault", lights.winner("onboard"));
        assertEquals("a-action", lights.winner("left"));
        a.close();
        assertEquals("z-action", lights.winner("left"));
        fault.close();
        z.close();
        assertEquals("base", lights.winner("onboard"));

        var lease =
            lights.submit(
                Lights.Task.state("lease", 80, () -> LightEffect.solid(LightColor.WARNING)));
        time.set(.2);
        lights.readInputs();
        lights.render();
        assertEquals("base", lights.winner("right"));
        lease.close();
        base.close();
      }
    }
  }

  @Test
  void progressCanFallFullDoesNotImplyReadyAndAnimationsClearOnTransitionAndReconnect() {
    // 动画转静态后检查槽清理，进度降低不应变成就绪状态。
    var p = LightsConfig.combatA();
    var time = new AtomicReference<>(0.0);
    var progress = new AtomicReference<>(1.0);
    var effect = new AtomicReference<>(LightEffect.chase(LightColor.PROGRESS));
    var io = new LightsIOSim(p);
    var inputs = new LightsIO.LightsIOInputs();
    try (var lights = new Lights(io, p, time::get)) {
      var h =
          lights.submit(
              new Lights.Task(
                  "mechanism",
                  Set.of("left"),
                  40,
                  Lights.TaskKind.PROGRESS,
                  effect::get,
                  progress::get,
                  10,
                  false));
      lights.readInputs();
      lights.render();
      effect.set(LightEffect.fill(LightColor.PROGRESS));
      time.set(.04);
      lights.readInputs();
      lights.render();
      io.updateInputs(inputs);
      assertEquals(1, inputs.clearedSlots);
      assertEquals(
          24,
          Arrays.stream(inputs.pixels, 8, 32)
              .filter(v -> v == LightColor.PROGRESS.packed())
              .count());

      progress.set(.25);
      time.set(.08);
      lights.readInputs();
      lights.render();
      io.updateInputs(inputs);
      assertEquals(
          6,
          Arrays.stream(inputs.pixels, 8, 32)
              .filter(v -> v == LightColor.PROGRESS.packed())
              .count());
      assertEquals(
          0, Arrays.stream(inputs.pixels).filter(v -> v == LightColor.READY.packed()).count());

      // 断连恢复使渲染缓存失效，模式切换释放临时任务。
      io.setConnected(false);
      lights.readInputs();
      time.set(.12);
      lights.render();
      io.setConnected(true);
      time.set(.13);
      lights.readInputs();
      lights.render();
      io.updateInputs(inputs);
      assertTrue(inputs.configured);
      assertTrue(inputs.writes >= 9);
      lights.modeChanged();
      assertEquals("", lights.winner("left"));
      h.close();
    }
  }

  @Test
  void commandDecoratorReleasesOwnTaskOnCancelWithoutAddingLightsRequirement() {
    // 装饰后保留被包装命令的资源要求；命令运行期间持有灯效任务，取消后释放。
    var p = LightsConfig.combatA();
    var time = new AtomicReference<>(0.0);
    var scheduler = Scheduler.getDefault();
    // 占用机构的命令只能在机器人使能时调度。
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    Mechanism mechanism = new Mechanism() {};
    var command = mechanism.run(Coroutine::park).named("decorated");
    try (var lights = new Lights(new LightsIOSim(p), p, time::get)) {
      var decorated =
          WithLights.decorate(
              command,
              lights,
              Lights.Task.state("aim", 40, () -> LightEffect.chase(LightColor.AIM)));
      assertEquals(Set.of(mechanism), decorated.requirements());
      scheduler.schedule(decorated);
      scheduler.run();
      assertEquals("aim", lights.winner("onboard"));
      scheduler.cancel(decorated);
      assertEquals("", lights.winner("onboard"));
      DriverStationSim.setEnabled(false);
      DriverStationSim.notifyNewData();
    }
  }

  @Test
  void pixelDirectionBlinkAlternateColorsAndPaletteAreImmutable() {
    var fill = LightEffect.fill(LightColor.PROGRESS);
    assertArrayEquals(
        new long[] {0, 0, LightColor.PROGRESS.packed(), LightColor.PROGRESS.packed()},
        fill.pixels(4, true, 0, .5));
    var blink =
        new LightEffect(
            LightEffect.Kind.BLINK, LightColor.RED, LightColor.BLUE, 1, .25, 12, 3, false, false);
    assertEquals(LightColor.RED.packed(), blink.pixels(1, false, .1, 0)[0]);
    assertEquals(LightColor.BLUE.packed(), blink.pixels(1, false, .3, 0)[0]);
  }

  @Test
  void persistentAllianceAndHealthPrioritySurviveExpiryAndRender() {
    var p = LightsConfig.combatA();
    var time = new AtomicReference<>(0.0);
    var alliance = new AtomicReference<Optional<Alliance>>(Optional.empty());
    var healthy = new AtomicBoolean(false);
    var precise = new AtomicBoolean(false);
    var io = new LightsIOSim(p);
    var inputs = new LightsIO.LightsIOInputs();
    try (var lights = new Lights(io, p, time::get)) {
      lights.installPersistent(alliance::get, healthy::get, precise::get);
      lights.readInputs();
      lights.render();
      // 未知联盟基础色显白，定位不健康时故障优先级最高覆盖基础色。
      assertEquals("health-fault", lights.winner("onboard"));
      io.updateInputs(inputs);
      assertEquals(LightColor.FAULT.packed(), inputs.pixels[0]);

      // 联盟已知红、定位健康但仍不精确：基础红被警告覆盖。
      alliance.set(Optional.of(Alliance.RED));
      healthy.set(true);
      precise.set(false);
      time.set(.2);
      lights.readInputs();
      lights.render();
      assertEquals("health-warning", lights.winner("onboard"));

      // 定位健康且精确：只剩联盟基础色；持久任务跨过期仍由 render 续租。
      precise.set(true);
      time.set(1000.0); // 远超 .1 秒租期，证明持久任务靠续租存活而非未过期。
      lights.readInputs();
      lights.render();
      assertEquals("base-alliance", lights.winner("onboard"));
      io.updateInputs(inputs);
      assertEquals(LightColor.RED.packed(), inputs.pixels[0]);

      // 联盟已知蓝：基础色显蓝，未知不被兜底为蓝。
      alliance.set(Optional.of(Alliance.BLUE));
      time.set(1000.04);
      lights.readInputs();
      lights.render();
      io.updateInputs(inputs);
      assertEquals(LightColor.BLUE.packed(), inputs.pixels[0]);
    }
  }
}
