# 6766 Practice · 训练场显示车

这是为练习场制作的原创示意模型。蓝色保险杠上的黄色标记和顶面箭头朝向车头。车架、轮子、角板、电机、走线、电池和镜头支架合在同一份 [model.glb](model.glb) 中。三维真值驱动整个模型，轮子没有独立转舵动画。只在 AdvantageScope 桌面端显示，不进入机器人构建，也不参与受力、定位或供电计算。

- 以新轮平放时的地面中心为 (0,0,0)，车头朝 +X，车左为 +Y。保险杠按 [Chassis](../../../../simulation/robots/combat-a/java/frc/sim/combata/Chassis.java) 的 0.90 m 方形画。标称轮心在 (±0.301361, ±0.301361, 0.0508) m，直径 101.6 mm。四梁下沿按新轮 100 mm 的示例绘制。实算情况以[车底轮廓、触点和轮载](../../README.md#怎么看出车架在坡上)为准。
- 三座相机支架取 [VisionConfig](../../../../src/main/java/frc/robot/subsystems/vision/VisionConfig.java) 的标称位置和朝向。镜头、上装和电器只作识别，无法据此量实车或推算重心。此模型没有按 6766 赛季实车或 MK5n 成套 CAD 标定。
- 使用 Three.js 的 GLTFExporter 导出，无外部纹理。以米为单位，在 Blender 中可按 `Corner`、`Camera tower`、`Power train` 和 `Alliance bumper` 分组编辑。导出 Y 向上的二进制 glTF，保持根节点。统一各网格的顶点属性，避免加载时不能合批。[config.json](config.json) 绕 X 轴旋转 90° 恢复场地 Z 向上。
- 在[训练布局](../../training.json)里勾选 `Simulation/GroundTruth3d`。车头朝东时应指向红墙，过坡时与底部轮轴同时抬起。黄框是另行投影到地面的保险杠位置，立体碰撞取决于当下高度和朝向。旧的 [1778 展示模型](../Robot_1778_2025/SOURCE.md) 仍用于机构示例。
