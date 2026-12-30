# 6766 综合练习场 · 3D 资产

这是为 practice-v3 建的原创训练场。使用 Three.js 的 GLTFExporter 导出标准二进制 glTF，尺寸为米。可在 Blender 中直接导入 [model.glb](model.glb)，编辑驾驶站端墙、护栏、中央桁架、立柱、训练桩、直坡及摆位标记。保持根节点、原点与导出轴向。无需安装建模工具即可驾驶。

- [config.json](config.json) 使用 [AdvantageScope 自定义资产](https://docs.advantagescope.org/more-features/custom-assets/) 的 3D Field 格式。按 16.518 × 8.043 m 内框配置尺寸和驾驶站。导出为 glTF Y 向上，加载时绕 X 旋转 90°。配置使用 `center-red`，模型中心对应 (0,0,0)。标签由本场布局提供，坐标和朝向直接使用，不在显示端再次换算。图案由 AdvantageScope 按 ID 显示。
- 画面、体积与视觉各有明确来源。图面尺寸见[摆场图](../../../../simulation/fields/practice/field.svg)。物理外形见 [Practice](../../../../simulation/fields/practice/Practice.java)。模拟相机读取 [原生标签布局](../../../../src/main/fieldmap/practice/practice-v3.json) 中的 14 个标签，不从三维网格识别。标签支架、胶带和驾驶台搁板没有额外的碰撞体。三根训练桩底座对应半径 12 cm 的固定碰撞圆柱，边界看 `Solid4` 至 `Solid6`。
- 改图后在原生场地页打开蓝方视角。叠加 `Simulation/Arena` 下的 Boundary、Solid、Mark 和 Tags，核对 A 桩 (6.259,−0.9785)、中央障碍西南角 (0.359,1.0215)、绿框中心 (−6.941,0.0215) 和北门柱 (−3.241,−0.8985)。另核对开局车心、发车方向和三面标签的高度及法向。改变几何须同步纸图、碰撞体、标签、轨迹与版本。

## 驾驶视图

- [新旧画面对照](../../../../specs/20261221-frc-simulation/report.md#练习场外观对照)使用同一局驾驶日志。地毯只留三个摆车十字、两条折返短线与绿框，完整测量线见摆场图。
- 端墙上 1、2 号标签安装在浅色下墙，5–10 号标签的背板落在窗框立柱上。侧边护栏的 13、14 号标签用独立支架。玻璃、台面和场外不放装饰。

## 双向直坡和标记

- 按 [Obstacles.BUMP](../../../../simulation/fields/practice/Obstacles.java) 在场地中心坐标 (−3.741, −3.1285) 放置 `Twin incline 15 deg 6766`。水平长度 1.12776 m，宽 1.60 m，坡口 0.015494 m，顶高 0.1654302 m。直面在中线两侧约 4.31 mm 处接水平顶缝。沿 Y 挤出剖面形成竖直端板。深色坡面两边以黄色标出侧缘，浅色窄边标出坡口。边饰不增加接触体。
- 在 Blender 量 `Slope 1.12776m x 1.60m` 的剖面顶点，排除坡口和侧缘的色条。用训练日志显示 `Simulation/Arena/RampOutline` 对齐双端与顶缝。`Mark0` 是投影到地毯的占地矩形。配合[侧视图](../../README.md#怎么看出车架在坡上)确认层次。
- 原生 3D Field 的 `gamePieces` 只用于画调试标记，无道具交互。`Contact` 对应 [model_0.glb](model_0.glb) 的粉色球心，`Axle` 对应 [model_1.glb](model_1.glb) 的白色轴心。白虚圈为场地 XZ 侧视的新轮参考直径 101.6 mm。小球和虚圈没有实体，磨损后的实际半径从日志读取。
- [训练车模型](../Robot_6766Training/SOURCE.md) 单独加载。早期不含直坡的练习日志配合其原版资产查看。
