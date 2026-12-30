# 6766 Practice · 训练场显示车

这是为练习场制作的原创示意模型。蓝色保险杠顶部的黄色箭头朝向车头。车架、轮子、角板、电机、走线、电池和镜头支架合在同一份 [model.glb](model.glb) 中。三维真值驱动整个模型，轮子没有独立转舵动画。只在 AdvantageScope 桌面端显示，不进入机器人构建，也不参与受力、定位或供电计算。

- 以新轮平放时的地面中心为 (0,0,0)，车头朝 +X，车左为 +Y。保险杠按 [ChassisAssembly](../../../../simulation/robots/combat-a/java/combata/installation/ChassisAssembly.java) 的 913.872 mm 方形画。保险杠整体含字标的水平范围为 ±456.936 mm，平地离地 50.8–177.8 mm。以本车车架宽 736.072 mm 加每侧 88.9 mm 的训练假设计算，见[1778 模型和 2025 规则依据](../../../../specs/20261230-native-pathplanner/research.md#训练车保险杠)。显示模型保留圆角，物理碰撞箱为直角。标称轮心在 (±0.301361, ±0.301361, 0.0508) m，直径 101.6 mm。四梁下沿按新轮 100 mm 的示例绘制。实算情况以[车底轮廓、触点和轮载](../../README.md#怎么看出车架在坡上)为准。
- 三座相机支架取 [VisionConfig](../../../../src/main/java/frc/robot/subsystems/vision/VisionConfig.java) 的标称位置和朝向。镜头、上装和电器只作识别，无法据此量实车或推算重心。此模型没有按 6766 赛季实车或 MK5n 成套 CAD 标定。
- 使用 Three.js 的 GLTFExporter 导出，无外部纹理。以米为单位，在 Blender 中可按 `Frame`、`Corner`、`Camera tower`、`Power train` 和 `Alliance bumper` 分组编辑。导出 Y 向上的二进制 glTF，保持根节点。统一各网格的顶点属性，避免加载时不能合批。[config.json](config.json) 绕 X 轴旋转 90° 恢复场地 Z 向上。
- 在[训练布局](../../training.json)里勾选 `Simulation/GroundTruth3d`。车头朝东时应指向红墙，过坡时与底部轮轴同时抬起。黄框是另行投影到地面的保险杠位置，立体碰撞取决于当下高度和朝向。旧的 [1778 展示模型](../Robot_1778_2025/SOURCE.md) 仍用于机构示例。

## 外观参考

- [SDS MK5n 产品说明](https://www.swervedrivespecialties.com/collections/all/products/mk5n-swerve-module)和[布局图 Rev 1](https://cdn.shopify.com/s/files/1/0065/4308/1590/files/MK5n_Layout_Drawing_REV1.pdf?v=1746412936)用于确定相邻角的镜像关系、倒挂电机、封闭齿轮罩、转向轴盖和下角板的形状。保留本车轮距、轮宽和梁高。
- [2910 Spectre 2025 技术手册第 5 页](https://drive.google.com/file/d/1bjl1LJRS1vXOiLeVq6HdaQw0rmdQOUhk/view)的底盘图可见方管、角板间的支撑柱和分区安装的电器。这里沿用这种结构层次，省去配重和赛季上装。
- [254 Undertow 2025 技术手册第 12 页](https://media.team254.com/2025/09/985607eb-2025-Tech-Binder-254.pdf#page=12)展示了镂空底板、横梁和四角安装空间。参考它的布局，保留 6766 的轮组和相机位置。
- [1678 Limestone 2026](https://www.citruscircuits.org/2026-robot)用 MK5n，电池和电器装在镂空底板上。这里把托盘降到主梁之间，便于俯视时分辨各部件。车架尺寸仍取本车参数。

模型独立绘制，未嵌入外队 CAD、商标或照片。见[同一帧的三个视角](../../../../specs/20261221-frc-simulation/report.md#训练底盘外观对照)。
