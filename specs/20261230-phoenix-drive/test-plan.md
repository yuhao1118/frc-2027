# 整车验收

按用户要求，不新增回归用例，不跑分项测试或重复试车。沿用[整车验收](../../docs/guidance/acceptance.md)的驾驶站、物理和供电检查。使用 macOS、Java 25、Combat A、练习场和种子 6766。

| 需求 | 输入和操作 | 判据 |
| --- | --- | --- |
| FR-001、FR-003 | 临时整车输入，蓝方从 (1.25, 1, 0°) 起步。预热 1.5 s，驾驶站满前进 2 s，再保持前进并加满左 0.6 s，回中 0.9 s。 | 真值速度超过 4 m/s 后，第二轴生效当拍的指令转为斜向，0.6 s 内车身向左至少 0.2 m 并继续前进。只取碰撞前的有效区间。对照输入、指令、实际速度、闭环模式及禁用停车。 |
| FR-002 | 现有 `pathfind-three-post` 自动，从练习场默认起点出发。 | 按[原标准](../../docs/reference/verification-scenarios.md#动态寻路)正向过门并停稳。若失败，记录首次偏差和停机情况，保留阈值。 |

临时输入由 SimSession 的 `leftStick(0,-1)`、`leftStick(-1,-1)` 和回中组成，使用 `simAcceptance` 的 `teleop-diagonal` 临时入口，按要求未保留此入口。手动复现可用下列第一条命令启动，蓝方 Teleop 下按相同时序操作 W 和 A。第二条用于自动验收。

```sh
unset AKIT_LOG_PATH HALSIM_EXTENSIONS
./gradlew run -PsimInput=gui -Pworld=practice -Dfrc.sim.pose=1.25,1,0
./gradlew --max-workers=1 :simAcceptance -Pscenario=pathfind-three-post -Pworld=practice -Dfrc.sim.vision.streams=false --no-build-cache
```

**结果**见 [spec.md](spec.md#4-最终结果)。斜向生效，三桩未通过。未操作图形驾驶站和实车，未做独立 REPLAY 或其他平台验收。
