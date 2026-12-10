using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using Grpc.Core;
using WarehouseGridSimulation.Contracts.Grpc;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Tasks;

namespace WarehouseGridSimulation.Skia.Http
{
    /// <summary>
    /// RCS 机器人状态实时监控 gRPC 服务实现。
    /// 基于 Protobuf 强类型高效传输全量小车快照。
    /// </summary>
    public class RobotMonitoringGrpcService : RobotMonitoring.RobotMonitoringBase
    {
        private readonly SimulationApp _app;

        public RobotMonitoringGrpcService(SimulationApp app)
        {
            _app = app ?? throw new ArgumentNullException(nameof(app));
        }

        public override Task<RobotStatusListResponse> GetRobotStatusList(GetRobotStatusListRequest request, ServerCallContext context)
        {
            var robots = _app.Robots;
            var response = new RobotStatusListResponse
            {
                Success = true,
                TimestampMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
                TotalCount = robots.Count,
                ActiveMode = _app.CurrentMode.ToString()
            };

            var sortingSnapshots = _app.CurrentMode == SimulationMode.Sorting
                ? _app.SortingTaskManager?.GetSnapshots()
                : null;

            foreach (var r in robots)
            {
                var item = new RobotStatusItem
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

            return Task.FromResult(response);
        }

        private static string GetRobotStatusText(RobotSnapshot r, IReadOnlyList<SortingTaskSnapshot> sortingSnapshots)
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

        private static string GetRobotTargetText(RobotSnapshot r, IReadOnlyList<SortingTaskSnapshot> sortingSnapshots)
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
