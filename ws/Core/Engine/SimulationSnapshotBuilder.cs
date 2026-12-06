using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using WarehouseGridSimulation.Core.Collision;
using WarehouseGridSimulation.Core.Geometry;

namespace WarehouseGridSimulation.Core.Engine
{
    /// <summary>
    /// 仿真快照构建器 (SimulationSnapshotBuilder)。
    /// 负责提取全机群实时状态、前瞻阻挡推算、任务状态及事件日志，构建不可变的权威状态快照。
    /// </summary>
    public static class SimulationSnapshotBuilder
    {
        public static SimulationSnapshot Build(
            SimulationEngine engine,
            IReadOnlyList<CollisionEvent> recentCollisions,
            IReadOnlyList<string> eventLogs)
        {
            // 从仿真引擎中提取运行态数据并组装发布不可变快照。
            // engine: 当前仿真引擎实例; recentCollisions: 最近发生的碰撞事件集合; eventLogs: 最近记录的事件日志集合。
            if (engine == null) return null;

            var robotSnapshots = engine.Robots.Select(r =>
            {
                var mc = engine.GetMotionController(r.Id);

                int? blockingId = null;
                string failureReason = null;
                if (mc != null && mc.HasPath && mc.CurrentPath.Count > 0)
                {
                    int nextIdx = mc.AuthorizedIndex + 1;
                    if (nextIdx < mc.CurrentPath.Count && mc.AuthorizedIndex >= 0 && mc.AuthorizedIndex < mc.CurrentPath.Count)
                    {
                        var from = mc.CurrentPath[mc.AuthorizedIndex];
                        var to = mc.CurrentPath[nextIdx];
                        blockingId = engine.ReservationManager.GetBlockingRobotId(r.Id, from, to);
                    }
                }

                var returnDiagnostic = engine.SortingCoordinator.GetReturnNavigationDiagnostic(r.Id);
                if (engine.TrafficCoordinator.TryGetAuthorizationFailure(r.Id, out var diagnostic)) { failureReason = diagnostic.Reason; blockingId ??= diagnostic.BlockingRobotId; } return new RobotSnapshot { Id = r.Id,
                    Position = r.Position,
                    PreviousPosition = r.PreviousPosition,
                    GridPosition = r.GridPosition,
                    IsManualOverrideActive = engine.RobotManager.ManualOverrideRobotIds.Contains(r.Id),
                    IsManualExitAwaitingConfirmation = engine.RobotManager.ManualExitAwaitingConfirmationRobotIds.Contains(r.Id),
                    HasPath = mc?.HasPath ?? false,
                    IsPathCompleted = mc?.IsPathCompleted ?? true,
                    LinearVelocity = r.LinearVelocity,
                    AngularVelocity = r.AngularVelocity,
                    MotionState = r.MotionState,
                    HasCargo = r.HasCargo,
                    IsWaitingForTask = r.IsWaitingForTask,
                    SortingStage = r.SortingStage,
                    CurrentTaskId = r.CurrentTaskId,
                    HasCollided = r.HasCollided,
                    CurrentPath = mc?.CurrentPath?.ToList() ?? new List<GridPoint>(),
                    CurrentTargetIndex = mc?.CurrentTargetIndex ?? 0,
                    AuthorizedIndex = mc?.AuthorizedIndex ?? 0,
                    TargetGrid = mc?.CurrentTargetGrid,
                    IsAwaitingAuthorization = mc?.IsAwaitingAuthorization ?? false,
                    WaitTimeSeconds = engine.ReservationManager.GetRobotWaitTime(r.Id),
                    BatteryPercentage = r.BatteryPercentage,
                    BlockingRobotId = blockingId,
                    AuthorizationFailureReason = failureReason,
                    ReturnNavigationState = returnDiagnostic.State,
                    PendingReturnTarget = returnDiagnostic.Target,
                    ReturnRequestSimulationTime = returnDiagnostic.RequestedSimulationTime,
                    ReturnRequestWallClockTimeSeconds = returnDiagnostic.RequestedWallClockTimeSeconds,
                    ReturnAttemptCount = returnDiagnostic.AttemptCount,
                    ReturnPlanningQueueDepth = returnDiagnostic.PlanningQueueDepth,
                    ReturnNavigationFailureReason = returnDiagnostic.LastFailureReason
                };
            }).ToList();

            var taskSnapshots = engine.TaskManager.Tasks.Select(t => new TaskSnapshot
            {
                Id = t.Id,
                PickName = t.PickStation.Name,
                PickPosition = t.PickStation.Position,
                DropName = t.DropStation.Name,
                DropPosition = t.DropStation.Position,
                Priority = t.Priority,
                Status = t.Status,
                AssignedRobotId = t.AssignedRobotId,
                WaitTimer = t.WaitTimer,
                FailureReason = t.FailureReason
            }).ToList();

            var occupiedCopy = new Dictionary<GridPoint, int>(engine.ReservationManager.OccupiedGrids);
            var reservedCopy = new Dictionary<GridPoint, int>(engine.ReservationManager.ReservedGrids);
            var collisionsCopy = recentCollisions != null ? recentCollisions.TakeLast(20).ToList() : new List<CollisionEvent>();
            var logsCopy = eventLogs != null ? eventLogs.TakeLast(30).ToList() : new List<string>();

            return new SimulationSnapshot
            {
                Tick = engine.Tick,
                SimulationTime = engine.SimulationTime,
                WallClockTimeSeconds = (double)Stopwatch.GetTimestamp() / Stopwatch.Frequency,
                IsRunning = engine.IsRunning,
                IsPaused = engine.IsPaused,
                TotalCollisionCount = engine.CollisionDetector.TotalCollisionCount,
                IsDeadlockActive = engine.LatestDeadlockReport?.IsDeadlockActive ?? false,
                DeadlockInfo = engine.LatestDeadlockReport?.ResolutionDetails ?? string.Empty,
                Robots = robotSnapshots,
                Tasks = taskSnapshots,
                OccupiedGrids = occupiedCopy,
                ReservedGrids = reservedCopy,
                CollisionEvents = collisionsCopy,
                LogEvents = logsCopy
            };
        }
    }
}
