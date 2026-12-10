# 实施任务

- [x] FR-001：把分支变基到 `main`，按 plan 的冲突取舍处理 19 个文件，确认分支位于 `main` 之上。
- [x] FR-002：电梯、手臂、intake 改为实现 `Mechanism`，合并目标写入；电梯补回高度常量。
- [x] FR-005、FR-011：`DriverControls` 提供机构按键的布尔查询；`ControlBindings` 改用 worktree 的键位和请求方法。
- [x] FR-003、FR-004：在 `superstructure/` 写出 30 个状态的命令与转移，删除旧宿主、阶段机和 `main` 的演示根图。
- [x] FR-006、FR-007、FR-008：经 `RobotOpMode` 调度根图；实现停止状态、禁用停车和交接不停输出。
- [x] FR-004：把 `SuperstructureTest` 的 37 个场景迁到用真实调度器驱动根图，按对照表补齐缺口，共 51 个用例。
- [x] FR-012：同步 README、ARCHITECTURE、AGENTS 和 `docs/reference` 的相关段落。
- [x] 提交迁移提交（`3012bef`）。
- [x] FR-010：增加 `HeldGamePieces`，在 `RobotContainer` 注册三个 `Source`，补充测试和日志契约文档。
- [x] 提交道具提交（`dad17c3`）。
- [x] 完成 test-plan 的 T1 到 T7，逐项记录实际结果，见 [验收报告](report.md)。
- [x] 核对最终 diff，写 report，交用户 review。
- [x] 再次变基到 `main` 的 `39cc5b6`，按 `main` 的改动适配并重新验证，提交 `20e48ce`，见 report 第 6 节。
