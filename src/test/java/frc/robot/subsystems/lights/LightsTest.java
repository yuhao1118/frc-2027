// 验证分区灯效仲裁、租期、释放及设备恢复后的渲染。
// 模拟 IO 提供像素与动画槽证据，不代表 CANdle 实机动画验收。
package frc.robot.subsystems.lights;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.commands.lights.WithLights;
import frc.robot.config.robots.Profiles;
import java.util.Arrays;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;
import org.wpilib.hardware.hal.HAL;

class LightsTest {
  @BeforeAll
  static void hal() {
    assertTrue(HAL.initialize());
  }

  @Test
  void priorityTiesPartitionsAndExpiredLeaseRestoreBaseForBothLayouts() {
    // 两种布局分别检查分区覆盖、同优先级排序和过期恢复。
    for (var p : List.of(Profiles.primary(), Profiles.secondary())) {
      var time = new AtomicReference<>(0.0);
      var io = new LightsIOSim(p.lights());
      try (var lights = new Lights(io, p.lights(), time::get)) {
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
    var p = Profiles.primary();
    var time = new AtomicReference<>(0.0);
    var progress = new AtomicReference<>(1.0);
    var effect = new AtomicReference<>(LightEffect.chase(LightColor.PROGRESS));
    var io = new LightsIOSim(p.lights());
    var inputs = new LightsIO.LightsIOInputs();
    try (var lights = new Lights(io, p.lights(), time::get)) {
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
    var p = Profiles.primary();
    var time = new AtomicReference<>(0.0);
    try (var lights = new Lights(new LightsIOSim(p.lights()), p.lights(), time::get)) {
      var command = new Command() {};
      var decorated =
          new WithLights(
              command,
              lights,
              Lights.Task.state("aim", 40, () -> LightEffect.chase(LightColor.AIM)));
      assertFalse(decorated.getRequirements().contains(lights));
      decorated.initialize();
      assertEquals("aim", lights.winner("onboard"));
      decorated.execute();
      decorated.end(true);
      assertEquals("", lights.winner("onboard"));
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
    assertThrows(IllegalArgumentException.class, () -> new LightColor(-1, 0, 0, 0));
  }
}
