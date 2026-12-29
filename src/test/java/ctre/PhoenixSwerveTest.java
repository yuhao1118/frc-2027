// 使用桌面 Pigeon 设备读回适配层写出的三轴角度和角速度。
// 倾斜转弯的解析值按机身轴推导，能识别把欧拉角速度直接写入设备的错误。
package ctre;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.Pigeon2;
import java.util.List;
import org.frcsim.physics.MujocoWorld.Pose;
import org.frcsim.physics.MujocoWorld.Velocity;
import org.frcsim.physics.SwerveChassis.Attitude;
import org.frcsim.physics.SwerveChassis.Spatial;
import org.frcsim.physics.SwerveChassis.State;
import org.frcsim.physics.Vector3;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.system.Timer;

class PhoenixSwerveTest {
  @Tag("world")
  @Test
  void deviceAxesFollowTheTiltedChassis() {
    assertTrue(HAL.initialize());

    try (var sensor = new Pigeon2(55, new CANBus())) {
      for (double sign : new double[] {-1, 1}) {
        verify(sensor, 10 * sign, 0, 0, 30 * sign, 0, 0);
        verify(sensor, 0, 10 * sign, 0, 0, 30 * sign, 0);
        verify(sensor, 0, 0, 10 * sign, 0, 0, 30 * sign);
      }

      verify(sensor, 10, -15, 38, 14, 21, 60);
    }
  }

  private void verify(
      Pigeon2 sensor, double roll, double pitch, double yaw, double dx, double dy, double dz) {
    double r = Math.toRadians(roll);
    double p = Math.toRadians(pitch);
    double h = Math.toRadians(yaw);
    var zero = new Vector3(0, 0, 0);
    var world =
        new Vector3(
            Math.toRadians(dx * Math.cos(h) * Math.cos(p) - dy * Math.sin(h)),
            Math.toRadians(dx * Math.sin(h) * Math.cos(p) + dy * Math.cos(h)),
            Math.toRadians(dz - dx * Math.sin(p)));
    var pose = new Spatial(zero, zero, zero, zero, r, p, world, zero, List.of(), List.of(), "");
    var velocity = new Velocity(0, 0, Math.toRadians(dz));
    var state =
        new State(
            new Pose(0, 0, h),
            velocity,
            velocity,
            List.of(),
            pose,
            new Attitude(1, 0, 0, 0),
            List.of(),
            List.of());
    var sim = sensor.getSimState();

    assertTrue(sim.setSupplyVoltage(12).isOK());

    // 本机 Device 轴信号默认 4 Hz，保持超过两个刷新周期。无需改动生产订阅频率。
    for (int i = 0; i < 115; i++) {
      PhoenixSwerve.writeGyro(sim, state);
      Timer.delay(.005);
    }

    double ax = sensor.getAngularVelocityXDevice().refresh().getValueAsDouble();
    double ay = sensor.getAngularVelocityYDevice().refresh().getValueAsDouble();
    double az = sensor.getAngularVelocityZDevice().refresh().getValueAsDouble();
    double rx = sensor.getRoll().refresh().getValueAsDouble();
    double ry = sensor.getPitch().refresh().getValueAsDouble();
    double rz = sensor.getYaw().refresh().getValueAsDouble();

    System.out.printf(
        "rpy %.1f %.1f %.1f device %.2f %.2f %.2f world %.2f %.2f %.2f%n",
        rx,
        ry,
        rz,
        ax,
        ay,
        az,
        sensor.getAngularVelocityXWorld().refresh().getValueAsDouble(),
        sensor.getAngularVelocityYWorld().refresh().getValueAsDouble(),
        sensor.getAngularVelocityZWorld().refresh().getValueAsDouble());

    assertEquals(roll, rx, .5);
    assertEquals(pitch, ry, .5);
    assertEquals(yaw, rz, .5);
    assertEquals(dx - dz * Math.sin(p), ax, 1);
    assertEquals(dy * Math.cos(r) + dz * Math.cos(p) * Math.sin(r), ay, 1);
    assertEquals(-dy * Math.sin(r) + dz * Math.cos(p) * Math.cos(r), az, 1);
  }
}
