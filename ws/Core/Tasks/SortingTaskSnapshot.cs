using WarehouseGridSimulation.Core.Geometry;

namespace WarehouseGridSimulation.Core.Tasks
{
    /// <summary>
    /// 供 UI 安全读取的分拣任务不可变快照。
    /// </summary>
    public sealed class SortingTaskSnapshot
    {
        public int TaskId { get; }
        public int? AssignedRobotId { get; }
        public int Priority { get; }
        public string PickStationName { get; }
        public GridPoint PickPosition { get; }
        public string DropStationName { get; }
        public GridPoint DropPosition { get; }
        public CargoType Cargo { get; }
        public string CargoCode { get; }
        public SortingTaskStatus Status { get; }
        public string FailureReason { get; }
        public double CreatedTime { get; }
        public double? AssignedTime { get; }
        public double? CompletedTime { get; }
        public float LoadingDurationRequired { get; }
        public float UnloadingDurationRequired { get; }
        public float CurrentStationTimer { get; }

        internal SortingTaskSnapshot(SortingTask task)
        {
            TaskId = task.TaskId;
            AssignedRobotId = task.AssignedRobotId;
            Priority = task.Priority;
            PickStationName = task.PickStation.Name;
            PickPosition = task.PickStation.Position;
            DropStationName = task.DropStation.Name;
            DropPosition = task.DropStation.Position;
            Cargo = task.Cargo;
            CargoCode = task.CargoCode;
            Status = task.Status;
            FailureReason = task.FailureReason;
            CreatedTime = task.CreatedTime;
            AssignedTime = task.AssignedTime;
            CompletedTime = task.CompletedTime;
            LoadingDurationRequired = task.LoadingDurationRequired;
            UnloadingDurationRequired = task.UnloadingDurationRequired;
            CurrentStationTimer = task.CurrentStationTimer;
        }
    }
}
