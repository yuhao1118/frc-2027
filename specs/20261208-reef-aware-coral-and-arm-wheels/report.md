# 验收报告

黑轮动画已修正：两组真实黑轮依据滚筒传感器角度绕各自轴旋转，灰色支架不随滚筒旋转。2025 Reefscape 场地下 Coral L2–L4 得分按 Localization 位姿与联盟自动选侧并锁定，arm 背离 reef 抬升、近距离按净空回收；启动待机 arm 保持竖直 UP。三项均已在桌面 SIM 与回放验证。

## 最终行为

**黑轮**。滚筒电机工作时，两组黑轮依据记录的 roller 角度绕自身轴旋转；arm 抬落只带动整组黑轮随支架改变姿态。灰色支架不随 roller 角旋转。

![黑轮旋转其一](../../.trae/verification/reef-aware-coral/screenshots/black-wheels/black_wheels_rotating_first.png)
![黑轮旋转其二](../../.trae/verification/reef-aware-coral/screenshots/black-wheels/black_wheels_rotating_second.png)

**Reef 选侧与净空等待**。Coral L2–L4 得分动作启动时按当前位姿判断 reef 近侧（LEFT/RIGHT）并锁定，arm 抬起时背离 reef 绕行；L2/L3 进入 PLACE 后要求退到安全放置距离才放行，未退远前保持等待且不误超时；取消后 reef 钳制仍生效，arm 停在安全角等待净空恢复再回收。定位不可信或联盟未知时不猜侧，三机构保持固定快照等待，日志记录原因。

![蓝方 L2 reef 等待](../../.trae/verification/reef-aware-coral/screenshots/blue-l2/reef_wait_exceeds_arm_timeout.png)
![蓝方取消净空等待](../../.trae/verification/reef-aware-coral/screenshots/blue-cancel/cancel_clearance_wait.png)

**启动待机**。首次使能且无机构动作时 arm 目标为 UP（π），禁用/使能不清除；首次有效机构动作后恢复正常 Idle.DOWN。目标 π，实测 3.13699 rad ≈179.74°。

![启动 arm UP](../../.trae/verification/reef-aware-coral/screenshots/black-wheels/startup_arm_up.png)

远辊组反向为显示映射假设，未声称实机齿轮方向已确认。

## 用户验收操作（Coral L2/L3）

| 步骤 | 操作 | 效果 |
| --- | --- | --- |
| 取料 | 按住 J（RT）至 `HeldPiece=CORAL_ARM`，松开 J | 物料到手 |
| 选层 | 点按 2 / 3（Dpad Down/Left） | 选 L2 / L3 |
| 准备 | 按住 K（LT） | 机构到位，arm 背离 reef 抬升 |
| 得分 | 继续按住 K 并按住 L（RB）至出料 | L2/L3 需退到安全放置距离才放行 |
| 退远 | 底盘退离 reef | 距离门通过，进入 AFTER |
| 回收 | `HeldPiece=NONE` 回 Idle 后松开 K/L | arm 按净空回收 |

## 验证

| 项目 | 环境 | 结果 |
| --- | --- | --- |
| 全量构建 | macOS 桌面 `./gradlew spotlessApply build` | 通过（181 tests / 0 fail / 0 skip） |
| 蓝方 L2 | SIM HALSIM | 锁 LEFT，arm 0→+200° 背侧抬升；PLACE 距离门等待 3.4s 无 fault，退远后完成 |
| 红方 L3 | SIM HALSIM | 锁 RIGHT，0→−200°，等待退远后完成 |
| 蓝方 L4 lock | SIM HALSIM | 锁 RIGHT，抬 arm −200°；转底盘约 150° 后 live 近侧变 LEFT，锁定值与目标不变；L4 无距离门进 AFTER，回收等待 3.4s 无 fault |
| 蓝方取消 | SIM HALSIM | 取消后 reefClampActive 保持、arm 约 +140.4° 等待 3.4s 无 fault；退远恢复 DOWN，保留料可再发动作 |
| 启动待机 | SIM HALSIM | arm 目标 π，实测 3.13699 rad ≈179.74° |
| REPLAY 蓝方 L2 | macOS 桌面 | 1607 共同时间点，mismatched_fields=[] |
| REPLAY 蓝方 L4 lock | macOS 桌面 | 2224 共同时间点，mismatched_fields=[] |

证据：构建全日志 [build.log](../../.trae/verification/reef-aware-coral/build.log)；SIM 日志与 REPLAY 审计 JSON 见 [acceptance-evidence.json](../../.trae/verification/reef-aware-coral/acceptance-evidence.json) 及各 `*-audit.json`。红 L3 与 cancel 未单独 REPLAY。

## 未验证

仅 macOS 桌面已验证（JUnit / SIM / REPLAY）。未跑 Windows/Linux 桌面构建；实车 commissioned=false 不运行，真实物理碰撞与传动方向未验；手柄最终手感由用户验收。

---

分支 `feature/1778-2025-superstructure` · spec r2（已批准）· 未提交/合并/推送。代码与 spec 由 GLM5.2 执笔，GLB 资产与构建/SIM/REPLAY 验证由 Trae 完成。状态：等待用户最终验收。
