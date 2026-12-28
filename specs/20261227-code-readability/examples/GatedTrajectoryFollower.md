# 每拍采一个目标，过门只交付一次

## 同一拍的数据

[GatedTrajectoryFollower.step](../../../src/main/java/frc/robot/pathplanning/follower/GatedTrajectoryFollower.java) 首拍从零时间增量、零请求开始。有上一拍时才读取上次请求，按车体能跟上的速度推进相位，最多到本门。相位、目标、误差、速度和门事件保存在同一个 `Step`。日志和通行检查都读它。

```java
var target = segment.sample(phase);
boolean clamped = gate.reached(phase);
double error = pose.getTranslation().getDistance(target.pose.getTranslation());
```

## 路线第二次经过同一个交点

[Gate](../../../src/main/java/frc/robot/pathplanning/planner/TrajectorySegment.java) 知道自己的通过时刻、方向、限速和停车要求。`canPass` 先排除停车门、过早到达、出口超速与指定朝向不合格的情形。位置在 10 cm 范围内就满足位置条件。否则只有上拍位置存在且两拍相距不超过 50 cm 才计算扫过的线段。实测速度沿门向的分量还须超过 0.10 m/s。

停车门由 `readyToSettle` 判断位置、朝向、速度和航向外推。持稳的连续时间归跟随器，漂出会重新计时。通过时发出一次带全程编号的事件。

## 统一参考与场地速度

[PoseController](../../../src/main/java/frc/robot/pathplanning/follower/PoseController.java) 用 `PPHolonomicDriveController` 合入参考前馈和位姿反馈。原生结果在车体系，换回场地系才能与上拍请求一起限加速度。命令通过检查后才把结果换成车体请求送入 Drive。近点用零速参考，寻路用轨迹采样。

沿线辅助须保留驾驶员的纵向速度，保向须保留两个平移轴。这两项仅对指定分量纠偏，用同一处标称值和限幅。
