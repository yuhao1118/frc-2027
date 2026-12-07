// Superstructure 原始输入快照：纯 record，由 DriverControls 构造，不加 @AutoLog。
// X/Back/B 上升沿由 DriverControls 用已记录值生成；按钮组合解析在 Superstructure.handleStateTransitions。
package frc.robot.subsystems.superstructure;

/** 驾驶员按钮 + 上升沿的纯输入快照。 */
public record SuperstructureInputs(
    boolean connected,
    boolean enabled,
    boolean lt,
    boolean rb,
    boolean rt,
    boolean a,
    boolean b,
    boolean x,
    boolean y,
    boolean back,
    boolean dpadUp,
    boolean dpadDown,
    boolean dpadLeft,
    boolean dpadRight,
    boolean xRising,
    boolean backRising,
    boolean bRising) {
  public static SuperstructureInputs empty() {
    return new SuperstructureInputs(
        false, false, false, false, false, false, false, false, false, false, false, false, false,
        false, false, false, false);
  }
}
