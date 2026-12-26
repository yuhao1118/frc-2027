# 在桌面模拟驾驶站和手柄

[SimDriver](common/sim/SimDriver.java) 选择联盟和模式，控制启动与停止。[GamepadState](common/sim/GamepadState.java) 描述一个端口的全部手柄输入。两个文件一起复制，再选下表中与项目匹配的一个年度实现，让 `sim/` 目录与 `package sim` 对应。机器人启动、按键绑定、操作步骤和验收判据由使用方负责。

| WPILib | 驱动 | 怎样检查输入 |
| --- | --- | --- |
| 2027 | [SimDriver2027](wpilib2027/sim/SimDriver2027.java) 使用 XboxControllerSim 和 DualSenseControllerSim，按标准 Gamepad 布局发包。按模式和名称选择 OpMode，支持 Utility。缺项或同模式同名有歧义时拒绝启动 | [SimDriver2027Test](tests/sim/SimDriver2027Test.java) 用 JUnit 和桌面 JNI 直接读回输入 |
| 2026 | [SimDriver2026](wpilib2026/SimDriver2026.java) 使用 XboxControllerSim 和 PS5ControllerSim。选项传 `""`，项目自行处理自动选择器。拒绝 Utility | [DriveExample](wpilib2026/DriveExample.java) 在 2026.2.1 桌面环境加 `-ea` 运行 |

## 同时操作两支手柄

在桌面 HAL 初始化后创建对应年度的 `SimDriver` 实例 `driver`，作为唯一驾驶站。下例使用这三个导入。

```java
import static sim.GamepadState.Button.*;

import sim.GamepadState;
import sim.SimDriver;
```

各阶段在不同的控制周期执行。**2027 版在周期末调用 `send`，下一轮开始时由机器人主循环统一读取。** 这样本轮日志记录的就是本轮实际使用的输入。场景脚本不要自行刷新驾驶站缓存。

独立测试没有机器人主循环，需像 [SimDriver2027Test](tests/sim/SimDriver2027Test.java) 那样在初始化完成时调用一次 `DriverStationBackend.observeUserProgramStarting()`，每次发包后用 `DriverStationBackend.refreshData()` 模拟下一轮读取。

```java
// 禁用时选模式并接入手柄。2027 的名称要与项目注册的选项一致。
var xbox = GamepadState.xbox();
var ps5 = GamepadState.ps5();
driver.select(SimDriver.Station.BLUE, SimDriver.Mode.TELEOP, "Teleop");
driver.pad(0, xbox);
driver.pad(1, ps5);
driver.send(false);

// 选项与输入就绪后，每个周期更新两支手柄，只发一次包。
driver.pad(0, xbox.leftStick(0, -0.5).press(LEFT_BUMPER));
var operator = ps5.triggers(0, 0.6).press(FACE_DOWN, RIGHT_BUMPER);
driver.pad(1, operator.dpad(GamepadState.Dpad.UP_RIGHT));
driver.send(true);

// 结束时两支手柄回中并禁用。确认禁用后调用 driver.detach()，随后停止发包。
driver.pad(0, xbox);
driver.pad(1, ps5);
driver.send(false);
```

端口为 0–5。只用一支时省略另一端口，两个端口也可以都用 Xbox 或都用 PS5。每次 `pad` 替换该端口的完整状态，未更新的端口保留原输入。`press` 在当前快照上增加按键并返回新快照。松开时从原来的中立快照重新组合。`driver.pad(1, GamepadState.UNPLUGGED)` 拔出第二支，下次传入 `GamepadState.ps5()` 或 `GamepadState.xbox()` 即可重连或换型号。

## 按位置选键

| 输入 | Xbox | PS5 DualSense |
| --- | --- | --- |
| `leftStick(x, y)`、`rightStick(x, y)` | 两轴各为 −1 到 1，右推 X 为正、前推 Y 为负 | 同左 |
| `triggers(left, right)` | LT、RT 各为 0 到 1 | L2、R2 各为 0 到 1，2026 适配还将正行程记为按下 |
| `FACE_DOWN`、`FACE_RIGHT`、`FACE_LEFT`、`FACE_UP` | A、B、X、Y | ×、○、□、△ |
| `LEFT_BUMPER`、`RIGHT_BUMPER` | LB、RB | L1、R1 |
| `LEFT_STICK`、`RIGHT_STICK` | 左右摇杆按下 | L3、R3 |
| `BACK`、`START`、`GUIDE` | View、Menu、Xbox 主键（仅 2027） | Create、Options、PS |
| `TOUCHPAD`、`MICROPHONE` | 不支持 | 两年均支持触控板按下，麦克风键仅 2027 支持 |
| `dpad(direction)` | `Dpad` 八向或 `CENTER`，2026 用 POV，2027 用方向键组合 | 同左 |

不支持的键会报错。只模拟按键和轴，触摸坐标、体感和震动不在范围内。移植到其他年份时，按该年度官方 API 适配设备并读回验证。
