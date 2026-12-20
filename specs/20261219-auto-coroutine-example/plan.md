# 实施计划

## 从自动下拉读到下一段

- FR-1 在 `opmode/auto/StraightOpMode` 旁新增 `ExampleOpMode`。照 `AutoFactoryTest.runTwoLines` 写 Commands v3 协程，外层不占资源。沿用 `super.start()` 和唯一根图。首段直接复用 straight，预览仅展示这段。
- FR-2 直线没有中间门，1 号门是末端停稳门，避免冷启动电梯还在复位就发请求。用占有 Drive 的命令停车，分别检查调度、等待结果、定位和请求即时就绪。退出只撤回本次未完成的请求。
- FR-3 `AutoFactory` 预热返程，`src/main/deploy/choreo/6766-A.chor` 使用相同模型和限速，由官方 2027 alpha 3 CLI 求解 `back.traj`。不得反转样本或拼接起点相同的 arc。整车在 `src/simtest/.../auto` 检查实际调度和真值。

下次换任务改具体 OpMode 和轨迹登记。跟随器和根图不依赖示例。验收同时检查单段与整段结果，不能把第一段的 SUCCESS 当成整次成功。
