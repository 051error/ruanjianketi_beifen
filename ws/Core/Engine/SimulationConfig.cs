using WarehouseGridSimulation.Core.Traffic;

namespace WarehouseGridSimulation.Core.Engine
{
    /// <summary>
    /// 仿真引擎配置参数。
    /// </summary>
    public class SimulationConfig
    {
        /// <summary>
        /// 统一、固定的仿真时间步长 (秒)，默认 0.1 秒 (10 Hz)。
        /// </summary>
        public float FixedDeltaTime { get; set; } = 0.1f;

        /// <summary>
        /// 用户请求的仿真时间倍率，仅改变物理 Tick 的墙钟执行频率。
        /// </summary>
        public float RequestedSpeedMultiplier { get; set; } = 1f;

        /// <summary>
        /// 引擎根据规划背压计算出的实际仿真时间倍率。
        /// </summary>
        public float EffectiveSpeedMultiplier { get; internal set; } = 1f;

        /// <summary>
        /// 发生独立碰撞时是否自动暂停仿真。
        /// </summary>
        public bool AutoPauseOnCollision { get; set; } = true;

        /// <summary>
        /// 机器人单段路径授权前瞻步数 (基于动力学最大制动距离 2 格 + 2 格安全冗余，统一为 4 格移动闭塞区间)。
        /// </summary>
        public int LookaheadAuthorizationSteps { get; set; } = 4;

        /// <summary>
        /// 远端预约持有但未取得确认栅格进展时的释放阈值（秒，设为 4.0 秒充分避免正常行车与转弯微调期间误撤销锁）。
        /// </summary>
        public float ReservationProgressTimeoutSeconds { get; set; } = 4.0f;

        /// <summary>
        /// 触发拥堵簇局部协同恢复所需的最少停滞车辆数。
        /// </summary>
        public int CongestionClusterMinimumRobots { get; set; } = 2;

        /// <summary>
        /// 局部拥堵簇协同重规划允许纳入的最大车辆数。
        /// </summary>
        public int CongestionClusterMaximumRobots { get; set; } = 10;

        /// <summary>
        /// 检测到循环等待死锁时是否自动触发在线协同重规划自适应脱困。
        /// </summary>
        public bool AutoReplanningOnDeadlock { get; set; } = true;

        /// <summary>
        /// 周期性死锁拓扑诊断执行时间间隔 (秒)，默认根据运行模式自适应 (后台独立工作线程模式为 1.0 秒，离散单步测试模式为 0.2 秒)。
        /// </summary>
        public float? DeadlockCheckIntervalSeconds { get; set; } = null;

        /// <summary>
        /// 三格移动闭塞延迟释放策略模式 (默认到达目标点后持续保留身后上一格占用保护，杜绝后车追尾)。
        /// </summary>
        public ThreeGridDelayReleaseMode DelayReleaseMode { get; set; } = ThreeGridDelayReleaseMode.RetainPreviousGridOnDestination;

        /// <summary>
        /// 是否启用长直道分段前瞻预约约束 (默认启用，直道小车前瞻预约只到直道尽头拐角点，严格待其到达拐点并完成自旋转向后，才允许向下一段新直道申请通行预约，避免隔空拦截垂直交叉车道)。
        /// </summary>
        public bool EnableStraightSegmentLookaheadConstraint { get; set; } = true;

        /// <summary>
        /// 局部死锁自愈无解时，是否允许自动升级触发全局全机群时空协同重规划 (默认禁用，防止运行时自动打断全图正常行驶机群导致碰撞)。
        /// </summary>
        public bool EnableGlobalReplanningOnDeadlock { get; set; } = false;

        /// <summary>
        /// 全局协同重规划触发防抖冷却时间 (秒)，避免高密度拥堵下连续高频触发全局重算。
        /// </summary>
        public float GlobalReplanningCooldownSeconds { get; set; } = 2.0f;

        /// <summary>
        /// 全局多智能体协同重规划求解超时上限 (毫秒)，提供充裕的时空协调求解预算。
        /// </summary>
        public int GlobalReplanningTimeoutMs { get; set; } = 3500;

        /// <summary>
        /// 是否启用后台独立工作线程自驱动物理仿真步进 (UI 宿主模式下启用，与渲染线程彻底解耦；离散单步测试模式下可禁用)。
        /// </summary>
        public bool EnableBackgroundWorker { get; set; } = false;
    }
}
