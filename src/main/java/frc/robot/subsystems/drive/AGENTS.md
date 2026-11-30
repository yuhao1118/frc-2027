# 底盘规则

Drive 是唯一底盘资源，IO 不注册 Subsystem。真实 IO 使用生成的 TunerSwerveDrivetrain，profile 工厂建立独立配置；不能修改共享生成常量。

所有目标经过 PathPlanner generator；它负责离散化、转向/轮速/轮力约束，DriveIOPhoenix 内部的 ModuleRequest 只发布四轮状态与轮力。Choreo 轮力用于诊断，当前前馈以 generator 为准。

高频队列保持 sample-major 和 FL/FR/BL/BR。sampleValid 表示位置观测质量，sampleRawValid 表示缓存转数/时间可用于标定；不能混用。断连、重启、过期时停止输出。

改模型运行 exportModels、轨迹生成、verify_assets、validateSeason；真实接口还要在 Windows/Linux 执行 phoenixSmoke 与实车验收。参考根架构、标定、日志契约。
