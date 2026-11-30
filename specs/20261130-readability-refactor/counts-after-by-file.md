# 重构后逐文件统计

本表由 `counts-after.json` 机械生成，使用与 before 相同的 Java AST / Python ast 口径；新增文件独立计入，不按差异行计数。

采样时间：`2026-11-30T13:58:05.389665+08:00`。共 91 文件、10868 物理行。生成 Java 排除，生成器自身计入。

try 包括资源管理/finally；catch 包括 Python except；else 包括 else-if/elif 连接。长方法 >80 物理行；复杂方法为代理 >=15 或分支嵌套 >=4；并集去重。数字不是缺陷数或删除目标。

## 1. 汇总对比

| 指标 | before | after | 变化 |
| --- | ---: | ---: | ---: |
| 文件 | 87 | 91 | +4 |
| 物理行 | 8662 | 10868 | +2206 |
| try | 39 | 46 | +7 |
| catch | 13 | 17 | +4 |
| if | 314 | 403 | +89 |
| else | 19 | 17 | -2 |
| 三目 | 131 | 1 | -130 |
| 方法 | 459 | 654 | +195 |
| 长方法 | 9 | 4 | -5 |
| 复杂方法 | 23 | 9 | -14 |
| 长或复杂 | 27 | 11 | -16 |

## 2. 生产 Java

| 文件 | try | catch | if | else | 三目 | 方法 | 长 | 复杂 | 并集 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `src/main/java/frc/robot/Constants.java` | 0 | 0 | 2 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/Main.java` | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/Robot.java` | 0 | 0 | 3 | 0 | 0 | 10 | 0 | 0 | 0 |
| `src/main/java/frc/robot/RobotContainer.java` | 1 | 1 | 8 | 0 | 0 | 20 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/auto/AutoConstants.java` | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/auto/AutoDefinition.java`（新增） | 1 | 1 | 1 | 0 | 0 | 5 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/auto/AutoSelector.java` | 0 | 0 | 3 | 0 | 0 | 7 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/auto/AutoSequence.java` | 6 | 5 | 22 | 2 | 0 | 31 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/auto/TrajectoryFollower.java` | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/auto/TrajectoryRepository.java` | 2 | 2 | 17 | 0 | 0 | 10 | 0 | 1 | 1 |
| `src/main/java/frc/robot/commands/drive/CharacterizationOptions.java`（新增） | 0 | 0 | 0 | 0 | 0 | 7 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/CharacterizeDrive.java` | 0 | 0 | 3 | 0 | 0 | 5 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/DriveToPose.java` | 0 | 0 | 13 | 3 | 0 | 16 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/DriveWithHeading.java` | 0 | 0 | 4 | 0 | 0 | 7 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/DriverVelocity.java` | 0 | 0 | 3 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/LockWheels.java` | 0 | 0 | 0 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/ResetDriverHeading.java` | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/TeleopDrive.java` | 0 | 0 | 1 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/WheelRadiusCalibration.java` | 0 | 0 | 6 | 0 | 0 | 6 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/lights/WithLights.java` | 2 | 1 | 1 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/IOFactory.java` | 0 | 0 | 9 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/LoopClock.java` | 0 | 0 | 0 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/MotorModels.java`（新增） | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/RobotProfile.java` | 2 | 2 | 24 | 0 | 0 | 13 | 0 | 2 | 2 |
| `src/main/java/frc/robot/config/RobotProfiles.java` | 0 | 0 | 2 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/RuntimeIdentity.java` | 0 | 0 | 3 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/Startup.java` | 2 | 2 | 8 | 1 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/robots/Profiles.java` | 0 | 0 | 0 | 0 | 0 | 8 | 0 | 0 | 0 |
| `src/main/java/frc/robot/controls/DriverControls.java` | 0 | 0 | 1 | 0 | 0 | 14 | 0 | 0 | 0 |
| `src/main/java/frc/robot/controls/DriverIO.java` | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/controls/DriverIOGamepad.java` | 0 | 0 | 1 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/field/FieldTransforms.java` | 0 | 0 | 1 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/localization/Localization.java` | 0 | 0 | 24 | 2 | 0 | 28 | 0 | 0 | 0 |
| `src/main/java/frc/robot/localization/VisionObservation.java` | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/simulation/PhysicsWorld.java` | 0 | 0 | 9 | 0 | 0 | 23 | 0 | 0 | 0 |
| `src/main/java/frc/robot/simulation/SensorFaults.java` | 0 | 0 | 2 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/Drive.java` | 0 | 0 | 14 | 0 | 0 | 25 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/DriveConstants.java` | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/DriveIO.java` | 0 | 0 | 0 | 0 | 0 | 9 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java` | 0 | 0 | 6 | 0 | 0 | 15 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/DriveIOSim.java` | 0 | 0 | 4 | 0 | 0 | 13 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/PhoenixConfiguration.java` | 0 | 0 | 1 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/PhoenixModuleRequest.java` | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/PhoenixSmoke.java` | 1 | 0 | 4 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/lights/LightColor.java` | 0 | 0 | 1 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/lights/LightEffect.java` | 0 | 0 | 5 | 0 | 0 | 9 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/lights/Lights.java` | 0 | 0 | 10 | 0 | 0 | 19 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/lights/LightsIO.java` | 0 | 0 | 0 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/lights/LightsIOCANdle.java` | 0 | 0 | 13 | 1 | 0 | 8 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/lights/LightsIOSim.java` | 0 | 0 | 4 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/CameraFrame.java` | 1 | 1 | 12 | 0 | 0 | 9 | 0 | 1 | 1 |
| `src/main/java/frc/robot/subsystems/vision/LimelightFrame.java` | 0 | 0 | 13 | 0 | 0 | 4 | 0 | 2 | 2 |
| `src/main/java/frc/robot/subsystems/vision/PhotonFrameSolver.java` | 0 | 0 | 3 | 1 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/Vision.java` | 1 | 1 | 4 | 0 | 0 | 5 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionConstants.java` | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionField.java` | 0 | 0 | 1 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionIO.java` | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOGroup.java` | 0 | 0 | 0 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOLimelight.java` | 0 | 0 | 1 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVision.java` | 0 | 0 | 0 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVisionSim.java` | 0 | 0 | 5 | 0 | 0 | 7 | 0 | 0 | 0 |
| `src/main/java/frc/robot/telemetry/FiniteRobotReplay.java` | 1 | 0 | 5 | 0 | 0 | 11 | 0 | 0 | 0 |
| `src/main/java/frc/robot/telemetry/FiniteSimulation.java` | 1 | 0 | 16 | 1 | 0 | 17 | 0 | 0 | 0 |
| `src/main/java/frc/robot/telemetry/LogAnalysis.java` | 1 | 1 | 25 | 0 | 0 | 24 | 0 | 1 | 1 |
| `src/main/java/frc/robot/telemetry/ModelExport.java` | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/telemetry/ReplayRunner.java` | 3 | 0 | 11 | 2 | 0 | 20 | 0 | 0 | 0 |
| `src/main/java/frc/robot/telemetry/ToolArguments.java`（新增） | 0 | 0 | 1 | 0 | 0 | 3 | 0 | 0 | 0 |

## 3. Python 工具/脚本

| 文件 | try | catch | if | else | 三目 | 方法 | 长 | 复杂 | 并集 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `scripts/generate_swerve.py` | 0 | 0 | 7 | 0 | 0 | 6 | 0 | 0 | 0 |
| `tools/build_review_assets.py` | 0 | 0 | 3 | 0 | 0 | 10 | 0 | 0 | 0 |
| `tools/check_documentation.py` | 0 | 0 | 8 | 0 | 0 | 2 | 0 | 0 | 0 |
| `tools/generate_trajectories.py` | 0 | 0 | 9 | 2 | 0 | 22 | 0 | 0 | 0 |
| `tools/lock_vendors.py` | 0 | 0 | 1 | 0 | 0 | 2 | 0 | 0 | 0 |
| `tools/summarize_validation.py` | 0 | 0 | 7 | 0 | 0 | 8 | 0 | 0 | 0 |
| `tools/validate_full_robot.py` | 0 | 0 | 2 | 0 | 0 | 1 | 0 | 0 | 0 |
| `tools/validate_replays.py` | 0 | 0 | 1 | 0 | 0 | 1 | 0 | 0 | 0 |
| `tools/verify_assets.py` | 0 | 0 | 5 | 0 | 0 | 5 | 0 | 0 | 0 |
| `tools/verify_systemcore.py` | 0 | 0 | 9 | 0 | 0 | 5 | 0 | 0 | 0 |

## 4. 测试

| 文件 | try | catch | if | else | 三目 | 方法 | 长 | 复杂 | 并集 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `src/test/java/frc/robot/RobotContainerTest.java` | 0 | 0 | 1 | 0 | 0 | 15 | 0 | 0 | 0 |
| `src/test/java/frc/robot/commands/auto/AutoSequenceTest.java` | 4 | 0 | 1 | 0 | 0 | 7 | 1 | 0 | 1 |
| `src/test/java/frc/robot/commands/drive/DriveAssistTest.java` | 3 | 0 | 0 | 0 | 0 | 6 | 0 | 0 | 0 |
| `src/test/java/frc/robot/config/RobotProfilesTest.java` | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/test/java/frc/robot/config/StartupWpilogTest.java` | 1 | 0 | 1 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/test/java/frc/robot/localization/LocalizationTest.java` | 0 | 0 | 0 | 0 | 0 | 5 | 0 | 0 | 0 |
| `src/test/java/frc/robot/simulation/PhysicsWorldTest.java` | 2 | 0 | 0 | 0 | 0 | 6 | 0 | 0 | 0 |
| `src/test/java/frc/robot/subsystems/lights/LightsTest.java` | 3 | 0 | 0 | 0 | 0 | 5 | 0 | 0 | 0 |
| `src/test/java/frc/robot/subsystems/vision/CameraFrameTest.java` | 1 | 0 | 0 | 0 | 0 | 5 | 0 | 0 | 0 |
| `src/test/java/frc/robot/subsystems/vision/LimelightFrameTest.java` | 0 | 0 | 0 | 0 | 0 | 7 | 0 | 0 | 0 |
| `src/test/java/frc/robot/subsystems/vision/PhotonPhysicsSimTest.java` | 1 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/test/java/frc/robot/subsystems/vision/VisionTest.java` | 2 | 0 | 3 | 0 | 0 | 7 | 0 | 0 | 0 |
| `src/test/java/frc/robot/support/FakeDriveIO.java` | 0 | 0 | 0 | 0 | 0 | 7 | 0 | 0 | 0 |
| `src/test/java/frc/robot/validation/SeasonValidationTest.java` | 4 | 0 | 15 | 2 | 1 | 18 | 3 | 2 | 3 |

## 5. 方法候选

以下仅是阈值候选，不要求继续拆分必要校验或测试矩阵。

| 文件 / 方法 | 行号 | 物理行 | 复杂度代理 | 嵌套 | 标记 |
| --- | --- | ---: | ---: | ---: | --- |
| `src/main/java/frc/robot/commands/auto/TrajectoryRepository.java::validate` | 129-177 | 49 | 23 | 3 | 复杂 |
| `src/main/java/frc/robot/config/RobotProfile.java::DriveModel` | 49-97 | 49 | 18 | 2 | 复杂 |
| `src/main/java/frc/robot/config/RobotProfile.java::RobotProfile` | 212-246 | 35 | 17 | 3 | 复杂 |
| `src/main/java/frc/robot/subsystems/vision/CameraFrame.java::rejection` | 59-106 | 48 | 27 | 2 | 复杂 |
| `src/main/java/frc/robot/subsystems/vision/LimelightFrame.java::parse` | 20-63 | 44 | 18 | 2 | 复杂 |
| `src/main/java/frc/robot/subsystems/vision/LimelightFrame.java::rejection` | 65-88 | 24 | 15 | 1 | 复杂 |
| `src/main/java/frc/robot/telemetry/LogAnalysis.java::fitCoupling` | 304-328 | 25 | 16 | 4 | 复杂 |
| `src/test/java/frc/robot/commands/auto/AutoSequenceTest.java::bothModelsAndAllPathsTrackIndependentTruthAndSettle` | 27-126 | 100 | 5 | 3 | 长 |
| `src/test/java/frc/robot/validation/SeasonValidationTest.java::run` | 144-303 | 160 | 11 | 2 | 长 |
| `src/test/java/frc/robot/validation/SeasonValidationTest.java::batch` | 359-440 | 82 | 22 | 4 | 长/复杂 |
| `src/test/java/frc/robot/validation/SeasonValidationTest.java::scriptedManualProducesRawDriverAndMotionLogsForBothProfiles` | 442-529 | 88 | 8 | 4 | 长/复杂 |

## 6. 排除文件

- `src/main/java/frc/robot/generated/ChoreoTraj.java`
- `src/main/java/frc/robot/generated/ChoreoVars.java`
- `src/main/java/frc/robot/generated/SwerveSimulationConstants.java`
- `src/main/java/frc/robot/generated/TunerConstants.java`

所有语法位置、方法位置、解析状态及源码 SHA256 均保存在 `counts-after.json`；本表不替代语义审查。
