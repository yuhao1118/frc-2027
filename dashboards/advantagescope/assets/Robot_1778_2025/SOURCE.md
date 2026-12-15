# 1778 Sub Zero 展示模型

原始模型来自 [FIRST1778/2025-Robot-Code-Public](https://github.com/FIRST1778/2025-Robot-Code-Public/tree/217cfdb6589dd6054423131d7f218d7c9b74bc71/AdvantageScopeUserAssets/Robot_1778)，MIT 许可与原署名保存在 `LICENSE.txt`。

`model.glb` 与 `model_0..2.glb` 保留原几何。`model_3.glb` 只保留手臂的灰色支架，原 Part 2 的黑色轮子按两根轴分别拆入 `model_5.glb`、`model_8.glb`，每组包含左右两只轮子，轴心移到模型原点。轮子外侧各加一条薄的浅色径向标记，方便观察原轮子转动；原自制灰色圆柱已移除。

`model_4.glb` 的活动场景只保留 intake 两块侧板；原 Part 5、Part 4 筒体分别拆入 `model_6.glb`、`model_7.glb`，轴心移到各自模型原点，保留橙色、青色轴向条纹。

拆分使用 Python 标准库读写 glTF 2.0 GLB，轮子与筒体复用源网格，表面标记使用带索引的长方体三角网格。每个新增模型沿用原 raw 坐标系，统一由 `config.json` 转到机器人坐标。

滚轮模型的全部三角网格使用索引，并保留一致的位置、法线属性，确保原筒体和新增条纹能被 AdvantageScope 原生几何合并器一起加载。`config.json` 设置 `disableSimplification=true`，保留尺寸较小的转动标记。

| 组件 | RobotState/RobotComponents 下标 | 关节局部轴心（米） | 滚动轴 |
| --- | --- | --- | --- |
| 手臂近 X 轮组 | 5 | (0.0597035382, 0, 0.5334) | Y |
| 手臂远 X 轮组 | 8 | (0.2451235382, 0, 0.5334) | Y |
| intake 滚轮（Part 5） | 6 | (-0.16321358, 0, 0.25552039) | Y |
| intake 居中滚轮（Part 4） | 7 | (-0.01455935, 0, 0.23578457) | Y |

两组手臂轮子共用记录的 Arm/RollerAngleRad，显示为相反方向，以示意夹料输送；原源码没有确认两轴传动比和实际转向，这个映射是展示假设。轴心来自源模型，不再使用人工安装点。两个 intake 电机与筒体的对应关系，以及电梯一级 h/2、二级 h 的级联比例也属于展示假设。模型用于观察传感器驱动的机构运动，不作为 6766 实车尺寸或传动测量依据。

## 仿真滚筒惯量估算

`ArmConfig.rollerJKgM2 = 0.0001` 是结构估算非 1778 实测：0.2 kg、半径 0.03 m 的实心轻型滚筒 J ≈ ½·m·r² = 0.5·0.2·0.03² = 0.00009 kg·m²，取 0.0001。旧值 0.002 使 MM 整机空载 IN 电流持续 >20 A 约 0.65 s，超过 1778 的 0.15 s coral 去抖而误确认料件；0.0001 让空载电流在去抖窗口内回落。控制阈值（Idle 10 A / Active 20 A）和 Phoenix 官方电流读取不变。
