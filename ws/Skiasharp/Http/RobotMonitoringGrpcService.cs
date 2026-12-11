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
            var snapshot = _app.CurrentSnapshot;

            var sortingSnapshots = _app.CurrentMode == SimulationMode.Sorting
                ? _app.SortingTaskManager?.GetSnapshots()
                : null;

            int completedCount = sortingSnapshots?.Count(s => s.Status == SortingTaskStatus.Completed) ?? 0;
            float simTime = snapshot?.SimulationTime ?? 0f;
            float efficiency = simTime >= 3.0f ? (float)((completedCount * 60.0) / simTime) : 0f;
            float avgWait = (robots.Count > 0) ? robots.Average(r => r.WaitTimeSeconds) : 0f;
            int collisionCount = snapshot?.TotalCollisionCount ?? 0;

            var response = new RobotStatusListResponse
            {
                Success = true,
                TimestampMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
                TotalCount = robots.Count,
                ActiveMode = _app.CurrentMode.ToString(),
                SimulationTime = simTime,
                CompletedTasksCount = completedCount,
                TaskEfficiencyPerMinute = efficiency,
                AverageRobotWaitSeconds = avgWait,
                TotalCollisionCount = collisionCount
            };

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
                    StatusText = RcsRobotMonitoringHelper.GetRobotStatusText(r, sortingSnapshots),
                    TargetText = RcsRobotMonitoringHelper.GetRobotTargetText(r, sortingSnapshots)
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
    }
}
