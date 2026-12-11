using System;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Tasks;

namespace WarehouseGridSimulation.Skia.Http
{
    public class RcsRobotStatusDto
    {
        public int Id { get; set; }
        public int GridX { get; set; }
        public int GridY { get; set; }
        public float WorldX { get; set; }
        public float WorldY { get; set; }
        public float Heading { get; set; }
        public float Battery { get; set; }
        public bool HasCargo { get; set; }
        public float LinearSpeed { get; set; }
        public string StatusText { get; set; }
        public string TargetText { get; set; }
        public int CurrentTaskId { get; set; }
        public string CurrentExternalTaskId { get; set; }
        public bool IsInWaitingZone { get; set; }
    }

    public class RcsRobotListResponseDto
    {
        public bool Success { get; set; }
        public string ErrorMessage { get; set; }
        public int TotalCount { get; set; }
        public int OnlineRobotsCount { get; set; }
        public string ActiveMode { get; set; }
        public long TimestampMs { get; set; }
        public float SimulationTime { get; set; }
        public int CompletedTasksCount { get; set; }
        public float TaskEfficiencyPerMinute { get; set; }
        public float AverageRobotWaitSeconds { get; set; }
        public int TotalCollisionCount { get; set; }
        public List<RcsRobotStatusDto> Robots { get; set; } = new List<RcsRobotStatusDto>();
    }

    /// <summary>
    /// RCS 机器人与系统监控状态构建帮助类。
    /// 为 HTTP 与 gRPC 监控端点提供唯一的数据提取与业务状态裁决源。
    /// </summary>
    public static class RcsRobotMonitoringHelper
    {
        public static RcsRobotListResponseDto BuildStatusResponse(SimulationApp app)
        {
            if (app == null)
            {
                return new RcsRobotListResponseDto { Success = false, ErrorMessage = "SimulationApp 未就绪" };
            }

            var robots = app.Robots;
            var snapshot = app.CurrentSnapshot;
            var map = app.CurrentMap;

            var sortingSnapshots = app.CurrentMode == SimulationMode.Sorting
                ? app.SortingTaskManager?.GetSnapshots()
                : null;

            int completedCount = sortingSnapshots?.Count(s => s.Status == SortingTaskStatus.Completed) ?? 0;
            float simTime = snapshot?.SimulationTime ?? 0f;
            float efficiency = simTime >= 3.0f ? (float)((completedCount * 60.0) / simTime) : 0f;
            float avgWait = (robots.Count > 0) ? robots.Average(r => r.WaitTimeSeconds) : 0f;
            int collisionCount = snapshot?.TotalCollisionCount ?? 0;

            int onlineCount = 0;
            foreach (var r in robots)
            {
                bool inWaiting = (map != null) ? map.IsWaitingStation(r.GridPosition) : r.IsWaitingForTask;
                if (!inWaiting)
                {
                    onlineCount++;
                }
            }

            var response = new RcsRobotListResponseDto
            {
                Success = true,
                TimestampMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
                TotalCount = robots.Count,
                OnlineRobotsCount = onlineCount,
                ActiveMode = app.CurrentMode.ToString(),
                SimulationTime = simTime,
                CompletedTasksCount = completedCount,
                TaskEfficiencyPerMinute = efficiency,
                AverageRobotWaitSeconds = avgWait,
                TotalCollisionCount = collisionCount
            };

            foreach (var r in robots)
            {
                bool inWaiting = (map != null) ? map.IsWaitingStation(r.GridPosition) : r.IsWaitingForTask;
                var item = new RcsRobotStatusDto
                {
                    Id = r.Id,
                    GridX = r.GridPosition.X,
                    GridY = r.GridPosition.Y,
                    WorldX = r.Position.X,
                    WorldY = r.Position.Y,
                    Heading = r.Position.Heading,
                    Battery = r.BatteryPercentage,
                    HasCargo = r.HasCargo,
                    LinearSpeed = r.LinearVelocity,
                    IsInWaitingZone = inWaiting,
                    StatusText = GetRobotStatusText(r, sortingSnapshots),
                    TargetText = GetRobotTargetText(r, sortingSnapshots)
                };

                if (sortingSnapshots != null)
                {
                    var task = sortingSnapshots.FirstOrDefault(s => s.AssignedRobotId == r.Id &&
                        s.Status != SortingTaskStatus.Completed &&
                        s.Status != SortingTaskStatus.Failed);
                    if (task != null)
                    {
                        item.CurrentTaskId = task.TaskId;
                        item.CurrentExternalTaskId = task.ExternalTaskId ?? $"#{task.TaskId}";
                    }
                }

                response.Robots.Add(item);
            }

            return response;
        }

        public static string GetRobotStatusText(RobotSnapshot r, IReadOnlyList<SortingTaskSnapshot> sortingSnapshots)
        {
            if (r == null) return "-";
            if (r.IsManualOverrideActive) return "人工控制";
            if (r.IsManualExitAwaitingConfirmation) return "退出归正";
            if (r.IsAwaitingAuthorization) return "等待避让";

            if (sortingSnapshots != null)
            {
                var task = sortingSnapshots.FirstOrDefault(s => s.AssignedRobotId == r.Id &&
                    s.Status != SortingTaskStatus.Completed &&
                    s.Status != SortingTaskStatus.Failed);
                if (task != null)
                {
                    if (task.Status == SortingTaskStatus.Loading) return "装货中";
                    if (task.Status == SortingTaskStatus.Unloading) return "卸货中";
                    if (task.Status == SortingTaskStatus.MovingToPick) return "前往上货";
                    if (task.Status == SortingTaskStatus.MovingToDrop) return "前往卸货";
                }
            }

            if (r.HasPath && !r.IsPathCompleted) return "作业行进中";
            if (r.IsWaitingForTask) return "等待任务";
            return "空闲待命";
        }

        public static string GetRobotTargetText(RobotSnapshot r, IReadOnlyList<SortingTaskSnapshot> sortingSnapshots)
        {
            if (sortingSnapshots != null)
            {
                var task = sortingSnapshots.FirstOrDefault(s => s.AssignedRobotId == r.Id &&
                    s.Status != SortingTaskStatus.Completed &&
                    s.Status != SortingTaskStatus.Failed);
                if (task != null)
                {
                    if (r.HasCargo || task.Status == SortingTaskStatus.MovingToDrop || task.Status == SortingTaskStatus.Unloading)
                    {
                        return $"{task.DropStationName ?? "卸货"}({task.DropPosition.X},{task.DropPosition.Y})";
                    }
                    return $"{task.PickStationName ?? "上货"}({task.PickPosition.X},{task.PickPosition.Y})";
                }
                if (r.SortingStage == SortingTaskStatus.MovingToWait)
                {
                    var dest = (r.CurrentPath != null && r.CurrentPath.Count > 0)
                        ? r.CurrentPath[^1]
                        : r.PendingReturnTarget;
                    if (dest.HasValue)
                    {
                        return $"返航({dest.Value.X},{dest.Value.Y})";
                    }
                    return "返航中";
                }
            }

            if (r.TargetGrid.HasValue)
            {
                return $"目标({r.TargetGrid.Value.X},{r.TargetGrid.Value.Y})";
            }
            return "-";
        }
    }
}
