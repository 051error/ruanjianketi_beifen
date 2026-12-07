using WarehouseGridSimulation.Core.Map;

namespace WarehouseGridSimulation.Core.Tasks
{
    /// <summary>
    /// 分拣货物种类。
    /// </summary>
    public enum CargoType
    {
        StandardBox = 0,
        Fragile = 1,
        ColdChain = 2,
        HeavyDuty = 3,
        SmallParcel = 4
    }

    /// <summary>
    /// 分拣任务全生命周期状态。
    /// </summary>
    public enum SortingTaskStatus
    {
        Pending = 0,
        MovingToWait = 1,
        MovingToPick = 2,
        Loading = 3,
        MovingToDrop = 4,
        Unloading = 5,
        Completed = 6,
        Failed = 7
    }

    /// <summary>
    /// 分拣任务实体 (上货区 -> 卸货区)。
    /// </summary>
    public class SortingTask
    {
        public int TaskId { get; }
        public Station PickStation { get; }
        public Station DropStation { get; }
        public CargoType Cargo { get; }
        public string CargoCode { get; }
        public string ExternalTaskId { get; }
        public int Priority { get; }

        public int? AssignedRobotId { get; internal set; }
        public SortingTaskStatus Status { get; internal set; } = SortingTaskStatus.Pending;
        public string FailureReason { get; internal set; }

        public string ExternalStatus => Status switch
        {
            SortingTaskStatus.Pending => "Pending",
            SortingTaskStatus.Completed => "Completed",
            SortingTaskStatus.Failed => "Failed",
            _ => "Running"
        };

        public double CreatedTime { get; }
        public double? AssignedTime { get; internal set; }
        public double? CompletedTime { get; internal set; }

        public float LoadingDurationRequired { get; set; } = 2.0f;
        public float UnloadingDurationRequired { get; set; } = 2.0f;
        public float CurrentStationTimer { get; internal set; } = 0f;

        internal SortingTask(int taskId, Station pickStation, Station dropStation, CargoType cargo, string cargoCode, int priority, double createdTime, string externalTaskId = null)
        {
            TaskId = taskId;
            PickStation = pickStation;
            DropStation = dropStation;
            Cargo = cargo;
            CargoCode = cargoCode;
            ExternalTaskId = string.IsNullOrWhiteSpace(externalTaskId) ? (string.IsNullOrWhiteSpace(cargoCode) ? taskId.ToString() : cargoCode) : externalTaskId;
            Priority = priority;
            CreatedTime = createdTime;
        }
    }
}
