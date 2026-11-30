# 相机 IO 规则

IO 取得未重复处理的完整帧，保留曝光、发布、同步质量、标签、求解类型和位姿。日志读取后由 Vision 过滤并发布，不在异步设备线程做融合。

PhotonVision 优先 MultiTag；缺少多标签时历史 IMU 航向参与求解，标记 independentHeading=false。外参 m/rad；Pigeon 安装角用度，不混用。

SIM 相机从独立物理世界曝光历史生成图像投影，延迟交付时解算，不能从 FusedPose 生成观测。Limelight 使用 wpiblue，延迟只减一次；legacy 字段仅兼容输入，不代表已校准。

参见 localization/AGENTS 和日志契约。每个相机 commissioning 独立，名称和后端由选中 profile 决定。
