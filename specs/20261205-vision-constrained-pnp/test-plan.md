# 测试计划

范围：本次必需的模式（SIM/REPLAY）、平台（桌面 macOS）、场景（Constrained 单/多 tag、缺内参 matrix/dist 分别/航向/角点/seed/失败、关联 yaw 仅融合平移、断连 health、SIM 同入口、REPLAY 结构恢复、±π 两侧连续性、MultiTag 无历史/长期独立、双已知 Tag 参与、未知重复 ID 终态、歧义 -1 无 seed）与标准 build。

源日志选择规则：SIM 日志由 `./gradlew run` 在本机生成，`.wpilog` 写入 worktree 当前目录 `logs`（即 `<worktree>/logs`）。`Robot.java` 虽有 `frc.log` 读取，但 `build.gradle` 的 JavaExec 仅透传 `frc.sim.pose`/`frc.sim.alliance`/`frc.sim.seed`，未透传 `frc.log`，故标准 `./gradlew run` 不能用 `-Dfrc.log=<目录>` 覆盖；本次按实际默认路径 `<worktree>/logs` 记录，不改 `build.gradle`。REPLAY 源日志取本次 SIM 实际运行输出，按元信息/场景筛选，不虚构尚不存在的文件。REPLAY 由 `AKIT_LOG_PATH` 指向源 `.wpilog`，输出 `LogFileUtil.addPathSuffix(path, "_replayed")` 写源文件同目录加 `_replayed`。观测用 AdvantageScope 读取 `/RealOutputs/` 字段。回放不重跑原 Photon 求解。

| ID | 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 |
| --- | --- | --- | --- | --- |
| T01 | FR-001/002 | 删除 commissioned 后默认启用全部相机 | `./gradlew build`；单元测试断言 `VisionConfig.combatA().cameras().size()==3` 且无 `commissioned` 访问器；`VisionIOCombatA.buildCameras` 产 3 台 IO | 编译通过；测试通过；无 `commissioned` 字段 |
| T02 | FR-003/004/007/008/017 | Constrained 可靠 seed（headingFree=false） | `FrameObservationSolverTest`：无 MultiTag、1 个已知 Tag（歧义 0.1）、有效内参、有效曝光航向 | 返回 `CONSTRAINED`；`independentHeading=false`；`headingFree=false`；调用前 `resetHeadingData` 注入曝光航向；`ambiguity`=0.1（原始值）；`rejection()` 返回空串（通过 Vision 筛选，产生 `hasHeading=false`） |
| T03 | FR-003/004/007/008/017 | Constrained 高歧义 seed（headingFree=false） | `FrameObservationSolverTest`：无 MultiTag、1 个已知 Tag（歧义 0.9 >0.2）、有效内参、有效曝光航向 | 返回 `CONSTRAINED`；`independentHeading=false`；`ambiguity`=0.9（原始值）；**`rejection()` 不返回 `WeakSingleTag`**（CONSTRAINED 在例外列表），通过 Vision 筛选产生 `hasHeading=false`；不只测 Solver 返回枚举 |
| T04 | FR-005 | Constrained empty + 可靠 seed 返回 SINGLE_TAG_PNP | `FrameObservationSolverTest`：可靠 seed（歧义 0.1）+ 确定性官方边界使 native 返回 empty——构造 >10 个合法已知 Tag（native 支持 1～10 Tag，超过返回失败），seed Tag 歧义 0.1，其余 Tag 歧义 ≥0.5 | 返回 `SINGLE_TAG_PNP`；`independentHeading=true` |
| T05 | FR-005 | Constrained empty + 高歧义 seed 不当合格观测 | `FrameObservationSolverTest`：高歧义 seed（歧义 0.9）+ 同 T04 >10 合法已知 Tag 边界使 native 返回 empty | 不产生 `SINGLE_TAG_PNP`；回退航向辅助或 `NO_SOLUTION` |
| T06 | FR-006 | 缺内参跳过 Constrained（matrix 与 dist 分别） | `FrameObservationSolverTest`：(a) `getCameraMatrix` 返回 empty、dist 正常；(b) `getDistCoeffs` 返回 empty、matrix 正常。其余同 T02 | 两种分别不调用 Constrained；回退 `SINGLE_TAG_PNP` 或 `HEADING_ASSISTED_SINGLE_TAG` |
| T07 | FR-006 | 缺曝光航向跳过 Constrained | `FrameObservationSolverTest`：`heading.apply(time)` 返回 empty | 不调用 Constrained；回退 `SINGLE_TAG_PNP` 或 `NO_SOLUTION` |
| T08 | FR-006 | 无可见已知标签 / 未知重复 ID 终态 | `FrameObservationSolverTest`：(a) 所有目标 ID 不在 `fieldTagIds`；(b) 未知 ID 经 `countValidTags` 返回 0、重复 ID 同 | (a) 不调用 Constrained、`NO_SOLUTION` 或 `tagCount=0`；(b) `frame()` 的 `countValidTags` 对未知/重复返回 0 → `tagCount=0` → `rejection` NoTags，最终不能 Published |
| T09 | FR-006 | 已知 Tag 角点非 4 或非有限；无可用 seed | `FrameObservationSolverTest`：(a) 已知 Tag `getDetectedCorners().size()!=4` 或含非 finite；(b) 所有候选 `poseAmbiguity==-1`（无有效非负歧义） | (a) 整帧不调用 Constrained，回退可靠 PnP/Trig（其他候选继续仅指 seed 有限 Pose/有效歧义筛选）；无其他有效候选则回退；(b) 无 seed 候选（-1 不回填为 0），跳过 Constrained，回退 |
| T10 | FR-009 | 逐相机 Connected 日志 + 断连重连 | `VisionTest`：`inputs.connected` 含 true/false 混合；断连→重连且无 Tag 时 `Connected=true` 但无 Published 帧；`updateInputs` 后检查 `Logger` 输出。SIM 静止运行观测 Connected 三相机启动 false→true、Healthy false→true 逐项一致 | `Vision/<camera>/Connected` 逐相机输出正确值；断连重连无 Tag 时 `Connected=true`、`Vision/Healthy` 可 false（0.5 s 内无 Published）；`Vision/Healthy` 语义不变。**部分覆盖**：启动过程非运行中断连→重连无 Tag 证据，T10 完整断连→重连场景部分覆盖 |
| T11 | FR-010 | Dashboard 展示真实字段 | 代码审读 `dashboards/advantagescope/vision.json` + SIM 观测 | 无 `ResidualMeters` 引用；展示逐相机 `Connected`、`Decision`、`Vision/Healthy`；不扩展其他布局 |
| T12 | FR-011 | 无新增字段/gate | 代码审读：搜索 `Alert`/`CalibrationPresent`/`ConstrainedHeadingFree`/`samplePose`/`lastAcceptedByCamera` 在 vision 包 | 无新增 |
| T13 | FR-012 | SIM 内参链路 + MultiTag 无历史/长期独立 + 双已知 Tag 参与 | `./gradlew run -Dfrc.sim.seed=6766`；SIM 启动后观测 `Vision/<camera>/Connected` 与 CONSTRAINED 帧出现；`FrameObservationSolverTest` 子案例：(a) MultiTag 无历史航向仍 disabled 初始化（`suitableForInitialization` 不读 headingBuffer）；(b) MultiTag 长期独立 yaw 修正（成功 `independentHeading=true` 不被 Constrained 覆盖）；(c) 无 MultiTag 但两个已知 Tag 可参与 Constrained（native 支持 1～10 Tag） | SIM 中 CONSTRAINED 帧出现（第一帧后内参可见）；读取端复用 `VisionIOPhotonVision`；无 sim-only 求解；(a)(b)(c) 行为符合预期 |
| T14 | FR-013 | REPLAY 恢复 CONSTRAINED 帧 + 关联 yaw 仅融合平移 | `AKIT_LOG_PATH="$PWD/logs/akit_26-12-05_18-28-03.wpilog" ./gradlew run`；5秒 BUILD SUCCESSFUL、RobotMode REPLAY、HardwareConfigured false；产物 `logs/akit_26-12-05_18-28-03_replayed.wpilog`。官方 RobotPy2027.0.0a8 wpilog/wpistruct 解析，FrameObservation 实际 109bytes，solve int32 | 共同完整周期 18 个所选字段比较 0 差异（Frames/Connected/Cameras/TagIds/TagCameraIndices/DroppedFrames、逐相机 Connected/Decision、Healthy、Vision/Decisions、Localization 逐相机 Decision、AcceptedVision 1053 变化记录），3174 独立帧恢复；最后 timestamp 2530957245359000。比较为 18 个所选字段，非所有字段；不声称所有旧 schema 日志兼容。源日志残尾 1 末周期 timestamp2530957255758000（仅 Timestamp/RealOutputs/Vision/Decisions/Localization/FusedPose，无 Frames/Odometry 输入）REPLAY 未处理，结果 JSON 明确报告残尾。yaw std=1e6 由现有 `Localization.fuseObservation` 代码与关联 yaw 测试共同证明，实际日志未记录每观测 yaw std，不能声称直接从日志量到 1e6。不重新运行 Constrained。结果见 report.md |
| T15 | FR-014 | ±π 两侧 yaw 连续性 | `FrameObservationSolverTest`：用**同一合法几何**，分别在曝光航向 π−ε 与 −π+ε 两侧构造场景调用 Constrained | wrap 后 yaw 误差与平移均连续且 finite；两侧结果连续过渡。`headingFree=false` 覆盖 seed yaw，故跨边界 seed 本身不能单独证明 native 连续性——必须两侧曝光航向分别测。若 native 返回 empty，该场景不记精度通过。缺 heading empty 与 native 失败回退另属 T07/T06，不在本项 |
| T16 | FR-015 | 标准 build | `./gradlew build` | Spotless + 编译 + 全部测试通过；JNI 桌面加载 |
| T17 | FR-016 | SIM Constrained 对曝光时刻 GroundTruth（静止） | `HALSIM_EXTENSIONS="$PWD/build/jni/release/libhalsim_ds_socket.dylib" ./gradlew run -Dfrc.sim.seed=6766 -Dfrc.sim.pose=2.5,2,0`；seed6766，macOS WPILib2027alpha8，RobotMode SIM、HardwareConfigured false，/DriverStation/Enabled 整运行 false，GroundTruth 静止 (2.5,2,0)。未关闭 MultiTag、无 fake 观测，复用真实 IOPhotonVision/SIM NT 发布内参 | **静止已实测**：独立帧 3174，Constrained1051（全单 Tag、全部 independentHeading=false），按 (cameraIndex,sequence,captureTime) 去重对 captureTime 插值 GroundTruth，1051 帧全对齐 alignmentMissing0；p50=.000813m、p95=.001745m（1.745mm）、max=.002722m。r3 ≥20/p95≤.15m 静止数值门槛达成。**运动未覆盖**：MAC_LOCKED_USE_NOT_READY:timed_out，官方 DS 运动输入未操作；不推广实车误差或运动表现 |
| T18 | FR-017 | `rejection()` WeakSingleTag 例外含 CONSTRAINED | `FrameObservationSolverTest`：构造 CONSTRAINED 帧（seed 歧义 0.9），调用 `rejection(field, now)` | `rejection()` 不返回 `WeakSingleTag`；返回空串（通过有限值/时间/tagCount/场地/高度筛选）；测试经 `rejection()` 或 Vision 过滤路径断言 `hasHeading=false`，不只测 Solver 返回枚举 |

## 未验证项

| 项目 | 理由 |
| --- | --- |
| 实车定位精度 | 需实车部署与用户授权，本 spec 范围内不执行 |
| 实车相机内参标定 | 需 PhotonVision 网页操作与实车，本 spec 范围内不执行 |
| SystemCore Constrained 耗时实测 | 官方称 roboRIO ≤2 ms，SystemCore 未实测；SIM 记录诊断，非硬门槛 |
| Windows/Linux 平台 | 当前仅 macOS 桌面验证；本机 build 仅验证 macOS，Windows/Linux 须在对应平台另测 |
| JNI 桌面执行（macOS 单 Tag 理想几何） | 已由独立 probe 验证：`python3 .trae/native-probe/run_probe.py`（javac/java 返回 0，PhotonVision `dev-v2027.0.0-alpha-2-90-g36248706`，Temurin 25.0.2 macOS aarch64，native 取自 `build/jni/release`，官方 RuntimeLoader 加载）。正面/斜视单 Tag 无 heading 返回 empty；有效 heading 平移误差约 0.00004/0.00002 m。证据 `.trae/native-probe/REPORT.md`、`ConstrainedProbe.java`、`java.out`、`java.err`、`run.log`、复跑 `/tmp/frc-vision-native-probe-final.log`。基线 build 62 tests/0 failure（非新行为验收）。只证明 JNI 可执行，非实车/融合/完整 SIM 精度 |
| 未由本 probe 验证的边界 | MultiTag、新 Solver 分支、真实内参 NT 往返、±π 连续性、噪声/延迟、REPLAY、完整 SIM、实车、Windows/Linux 均未验证；实车精度、内参标定、SystemCore 耗时、跨平台加载仍在本 spec 范围外 |
| native Optional 成功 ≠ 收敛/精度 | 100 迭代上限直接 return x，未实测收敛性与平移对 seed 依赖；理想几何极小误差不代表实车或带噪 SIM 精度 |
| 新枚举 REPLAY 兼容 | WPILib 2027alpha8 StructGenerator.genEnum 按 ordinal 写 int32（4 字节），追加 CONSTRAINED 保持旧编号但 schema 描述变化。本次 REPLAY 已完成：3174 独立帧恢复，共同完整周期 18 个所选比较字段 0 差异（Frames/Connected/Cameras/TagIds/TagCameraIndices/DroppedFrames、逐相机 Connected/Decision、Healthy、Vision/Decisions、Localization 逐相机 Decision、AcceptedVision 变化记录），源日志残尾 1 末周期未处理、结果 JSON 明确报告。比较为 18 个所选字段，非所有字段；不声称所有旧 schema 日志兼容，不造兼容层。`FrameObservation` 实际 109 字节，证据由 RobotPy 2027.0.0a8 DataLogReader 读取 sim 日志 schema 得到。结果见 report.md |
| 0.15 m SIM 门槛（静止） | r3 已批准的验收门槛；**静止已实测**：p95=.001745m（1.745mm）、max=.002722m，1051 帧 Constrained 全 independentHeading=false。无"现有航向辅助同场景基线"实测对比。不能推广实车误差或运动表现 |
| 0.15 m SIM 门槛（运动） | **运动未覆盖**：MAC_LOCKED_USE_NOT_READY:timed_out，官方 DS 运动输入未操作；T17 运动场景未覆盖 |
| 真实相机断连/重连 | **未实测**：启动过程 Connected false→true 已观测，但运行中断连→重连无 Tag 证据未覆盖；T10 完整场景部分覆盖 |
| 实车 CPU 耗时 | **未实测**：SIM 记录诊断，非硬门槛；SystemCore/roboRIO 耗时须实车 |
| high-ambiguity seed + headingFree=false 放宽 | 当前允许高歧义作 seed；静止 SIM 1051 帧全单 Tag independentHeading=false 通过；若运动 SIM 显示平移劣化再限制——需 review |

## 真实硬件操作

本 spec 范围内不执行实车部署、固件刷写或设备操作。如后续需实车验证 Constrained 精度，单独符合用户授权。
