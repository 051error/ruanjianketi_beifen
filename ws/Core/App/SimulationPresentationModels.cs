using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Tasks;

namespace WarehouseGridSimulation.Core.App
{
    /// <summary>
    /// 仿真运行模式。
    /// </summary>
    public enum SimulationMode
    {
        SingleRobot = 0,
        MultiRobot = 1,
        Sorting = 2
    }

    /// <summary>
    /// 对外统一呈现的任务信息。
    /// </summary>
    public class ExternalTaskInfo
    {
        public string TaskId { get; set; }
        public string Source { get; set; }
        public string Destination { get; set; }
        public string Status { get; set; }
        public string InternalStatus { get; set; }
        public int? AssignedRobotId { get; set; }
        public string FailureReason { get; set; }
    }

    /// <summary>
    /// 表示供应用界面读取的仿真运行状态。
    /// </summary>
    public readonly record struct SimulationStatus(
        bool IsRunning,
        bool IsPaused,
        float FixedDeltaTime,
        float RequestedSpeedMultiplier,
        float EffectiveSpeedMultiplier,
        string SpeedLimitReason,
        long EngineGeneration);

    /// <summary>
    /// 表示机器人到达终点时发布的不可变事件数据。
    /// </summary>
    public readonly record struct RobotDestinationReachedEvent(
        long EngineGeneration,
        int RobotId,
        GridPoint ReachedGrid);

    /// <summary>
    /// 表示异步后续航段规划完成时发布的不可变结果。
    /// </summary>
    public readonly record struct RobotPathPlanningCompletedEvent(
        long EngineGeneration,
        int RobotId,
        GridPoint Target,
        bool Success,
        NavigationIntent Intent,
        long RequestId,
        SortingNavigationFailureKind FailureKind = SortingNavigationFailureKind.None,
        string FailureReason = null);

    /// <summary>
    /// 表示人工控制退出后完成新的栅格扫描确认事件。
    /// </summary>
    public readonly record struct ManualOverrideExitConfirmedEvent(
        long EngineGeneration,
        int RobotId,
        GridPoint ConfirmedGrid);

    /// <summary>
    /// 表示人工控制退出后恢复原目标路径的异步规划结果。
    /// </summary>
    public readonly record struct RobotRecoveryPlanningCompletedEvent(
        long EngineGeneration,
        int RobotId,
        GridPoint Target,
        bool Success);
}
