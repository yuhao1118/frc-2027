# 6766 综合练习场 · 3D 资产

这是为 practice-v3 建的原创训练场。使用 Three.js 的 GLTFExporter 导出标准二进制 glTF，尺寸为米。可在 Blender 中直接导入 [model.glb](model.glb)，编辑命名的驾驶台、计分席、座席、护栏、中央桁架、立柱、软桩及标线组。保持根节点、原点与导出轴向。无需安装建模工具即可驾驶。

- [config.json](config.json) 使用 [AdvantageScope 自定义资产](https://docs.advantagescope.org/more-features/custom-assets/) 的 3D Field 格式。按 16.518 × 8.043 m 内框配置尺寸和驾驶站。导出为 glTF Y 向上，加载时绕 X 旋转 90°。从模型中心看，蓝方坐标 (x,y,z) 对应 (8.259−x,4.0215−y,z)，标签朝向同步转 180°。图案由 AdvantageScope 按 ID 显示。
- 画面、体积与视觉各有明确来源。图面尺寸见[摆场图](../../../../simulation/courses/practice-v3/field.svg)。物理外形见 [ArenaLayout](../../../../src/desktop/java/frc/robot/sim/ArenaLayout.java)。模拟相机读取 [Course](../../../../simulation/courses/practice-v3/java/org/frcsim/course/Course.java) 中的 14 个标签，不从三维网格识别。升起的支臂、轻质标签、胶带、工具桌和观众席没有额外的碰撞体。软桩只计罚时。
- 改图后在原生场地页打开蓝方视角。叠加 `Simulation/Arena` 下的 Boundary、Solid、Mark 和 Tags，核对 A 桩 (2,5)、中央障碍西南角 (7.9,3)、绿框中心 (15.2,4) 和低抓地带西南角 (12.1,6.05)。另核对开局车心、发车方向和三面标签的高度及法向。改变几何须同步纸图、碰撞体、标签、轨迹与版本。

机器人显示模型沿用队内已有的 [1778 展示资产](../Robot_1778_2025/SOURCE.md)。场地文件不包含该机器人。
