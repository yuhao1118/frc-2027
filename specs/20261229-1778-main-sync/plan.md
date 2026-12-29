# 同步方案

在独立工作区以 main #34 为基线整合远端 1778 的已提交内容。交付时保留原 1778 为第一父提交，main #34 为第二父提交。核对合并内容与验证结果后，直接快进更新 `feature/1778-2025-superstructure`。只读参考旧工作区已适配 #21 的目录映射，逐项对照两端已提交代码，排除混入的后续独立开发。

## 目录与职责

以 main 为参照，+ 为接回分支已有文件，~ 为按当前接口适配，= 为保留现状。

```text
src/main/java/frc/robot/
  ~ Robot.java、RobotContainer.java  恢复场地后选车型，按车型接设备、输入、周期、关闭
  + RobotVariant.java、field/ReefGeometry.java  车型身份与 Reef 几何
  = field/FieldAssembly.java、pathplanning/、opmode/  保留主线选图、导航与菜单
  ~ controls/{ControlsAssembly,DriverIO,DriverIOGamepad,DriverControls,ControlBindings}.java
      选择手柄布局，记录本拍输入，解释持按意图，按边沿提交选择
  ~ superstructure/Superstructure.java  只装一张根图，按车型选流程
  + superstructure/{GameContext,CoralGraph,AlgaeGraph,MechanismKinematics}.java
  ~ superstructure/SuperstructureConstants.java、subsystems/elevator/{Elevator,ElevatorConfig}.java
  + subsystems/arm/、subsystems/intake/  只在 SubZero 装配
  ~ subsystems/vision/、robotstate/  混合相机、健康、组件与持料显示
simulation/
  ~ core/、devices/ctre/  按现目录接多关节、辊与物理接口，保留主线轮胎与接触行为
  ~ robots/combat-a/java/combata/{CombatASimulation.java,installation/,world/,logging/}
  + robots/subzero-2025/java/subzero/  车型参数、负载与连杆，同包测试放 src/test/java/subzero/
~ gradle/simtest.gradle、src/test/、src/simtest/  保留主线分级并接回五个 SubZero 场景
~ README.md、ARCHITECTURE.md、AGENTS.md、模块规则、docs/reference/、docs/guidance/acceptance.md
~ simulation/README.md  共用桌面入口与车型物理边界
~ dashboards/advantagescope/README.md  车型入口、按键与日志
+ dashboards/advantagescope/subzero.json  保留四页内容，按主线桌面版本导出
```

## FR-1 兼容主线

沿用 FieldDefinition、FieldAssembly、Navigator、PoseState 和统一调度。用记录或选定的 2025 场地校验车型。保留单点、三桩和 Utility，不恢复旧 AutoFactory、旧路径接口或 simWorld 参数。默认车型在历年场地都能运行。设备读写、定位与上层调度沿用现有线程和顺序。

## FR-2 输入与流程

- 物理值只记录一次。默认车按主线工作。SubZero 的换侧、慢速、锁轮与选择只在其布局生效。X 和方向键仍按真实上升沿提交选择，Coral 与 Algae 的当前选择、持料归属和待提交值留在 GameContext。
- 按住的动作在 controls 从本拍快照给出语义。RT 对应地面拾取，LT 准备、RB 确认、B 回收、Back 换侧。A、Y 和方向键按当前业务模式解释，图只读对应动作或选择。使用已有输入与请求入口，避免二次采样、反向读取状态图、重复状态和每键一个类。
- 保持原图对交接、动作完成后重按、换目标先回收和故障的处理。改确认键只动输入映射。改变交接完成判据只动相关机构或图。未检测到物料时松键应退出，已挡光且放稳后松键应完成交接，不能用一个 whileTrue 取消整条链。

## FR-3 仿真与验证入口

沿用主线唯一 SimHardware 服务。通用物理计算留在 core，车型选择、设备对接和显示接回对应装配。SubZero 电梯仅由多刚体推进，默认车保留原有独立电梯。主控读实测快照，物理真值不参与控制。按主线测试分级核查旧测试是否仍被发现，按功能迁移有效检查，不复活已删除的旧练习路线。不改几何、标定或建轨参数。
