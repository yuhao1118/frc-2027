// 全车配电档位。根图只提供业务动作，保护档由电源管理器覆盖。
// 每台电机的供电上限由对应机构的 Config 决定。
package frc.robot.subsystems.power;

public enum PowerProfile {
  NORMAL,
  ELEVATOR_UP,
  CONSERVE,
  CRITICAL
}
