using System;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Motion;
using WarehouseGridSimulation.Core.Robots;

namespace WarehouseGridSimulation.Core.Traffic
{
    /// <summary>
    /// 交通协调器 (TrafficCoordinator)。
    /// 负责多机移动闭塞前瞻授权推进、长期未确认栅格进展的看门狗超时回收以及人工驾驶/物理包络覆盖栅格同步。
    /// </summary>
    public class TrafficCoordinator
    {
        private readonly Dictionary<int, float> _reservationProgressTimes = new Dictionary<int, float>();
        private readonly Dictionary<int, int> _reservationProgressIndices = new Dictionary<int, int>();
        private readonly Dictionary<int, GridPoint> _manualOverrideConfirmedGrids = new Dictionary<int, GridPoint>();
        private readonly Dictionary<int, GridPoint> _manualExitStartConfirmedGrids = new Dictionary<int, GridPoint>();
        private readonly Dictionary<int, AuthorizationFailureDiagnostic> _authorizationFailures = new Dictionary<int, AuthorizationFailureDiagnostic>();
        private readonly Dictionary<int, float> _authorizationFailureLogTimes = new Dictionary<int, float>();

        public sealed class AuthorizationFailureDiagnostic
        {
            public GridPoint FromGrid { get; init; }
            public GridPoint ToGrid { get; init; }
            public string Reason { get; init; }
            public int? BlockingRobotId { get; init; }
        }

        public bool TryGetAuthorizationFailure(int robotId, out AuthorizationFailureDiagnostic diagnostic)
        {
            // 获取指定机器人最近一次未通过的路径授权诊断信息。
            // robotId: 目标机器人全局唯一编号。
            return _authorizationFailures.TryGetValue(robotId, out diagnostic);
        }

        public void ResetProgressWatchdog(int robotId)
        {
            // 重置指定机器人的预约进展看门狗状态。
            // robotId: 机器人全局唯一标识编号。
            _reservationProgressTimes.Remove(robotId);
            _reservationProgressIndices.Remove(robotId);
            _authorizationFailures.Remove(robotId);
            _authorizationFailureLogTimes.Remove(robotId);
        }

        public void RemoveRobot(int robotId)
        {
            // 移除指定机器人的交通协调状态与看门狗记录。
            // robotId: 机器人编号。
            ResetProgressWatchdog(robotId);
            _manualOverrideConfirmedGrids.Remove(robotId);
            _manualExitStartConfirmedGrids.Remove(robotId);
        }

        public void Clear()
        {
            // 清空所有机器人的预约进展看门狗记录与人工控制状态。
            _reservationProgressTimes.Clear();
            _reservationProgressIndices.Clear();
            _authorizationFailures.Clear();
            _authorizationFailureLogTimes.Clear();
            _manualOverrideConfirmedGrids.Clear();
            _manualExitStartConfirmedGrids.Clear();
        }

        public void UpdateLookaheadAuthorizations(
            IReadOnlyList<SimulatedRobot> robots,
            IReadOnlyDictionary<int, MotionController> motionControllers,
            GridReservationManager reservationManager,
            SimulationConfig config,
            ISet<int> manualOverrideRobotIds,
            float dt,
            float simulationTime,
            Action<string> logAction,
            Func<int, GridPoint, bool> navigationAuthorizationGuard = null)
        {
            // 推进机群三格移动闭塞与路径前瞻步数动态授权。
            // robots: 当前受控的机器人列表; motionControllers: 运动控制器映射表; reservationManager: 栅格时空预约管理器; config: 仿真配置; manualOverrideRobotIds: 处于人工接管的机器人编号集合; dt: 步进时间间隔; simulationTime: 当前物理仿真累计时间; logAction: 交通诊断日志输出委托; stationAuthorizationGuard: 可选的工位准入业务授权守卫委托。
            if (robots == null || reservationManager == null) return;

            foreach (var robot in robots)
            {
                if (manualOverrideRobotIds != null && manualOverrideRobotIds.Contains(robot.Id)) continue;
                var controller = robot.Controller;
                if (controller != null && controller.HasPath && !controller.IsPathCompleted)
                {
                    int lookaheadSteps = (robots.Count <= 1) ? 9999 : config.LookaheadAuthorizationSteps;
                    while (controller.AuthorizedIndex < controller.CurrentPath.Count - 1 &&
                           controller.AuthorizedIndex < controller.CurrentTargetIndex + lookaheadSteps)
                    {
                        int fromIndex = controller.AuthorizedIndex;
                        int toIndex = fromIndex + 1;
                        GridPoint fromGrid = controller.CurrentPath[fromIndex];
                        GridPoint toGrid = controller.CurrentPath[toIndex];

                        if (navigationAuthorizationGuard != null && !navigationAuthorizationGuard(robot.Id, toGrid))
                        {
                            _authorizationFailures[robot.Id] = new AuthorizationFailureDiagnostic { FromGrid = fromGrid, ToGrid = toGrid, Reason = "路径会话禁止进入目标栅格", BlockingRobotId = null };
                            reservationManager.AccumulateWaitTime(robot.Id, fromGrid, dt, "路径会话禁止进入目标栅格");
                            break;
                        }

                        if (reservationManager.TryAcquireStepAuthorization(robot.Id, fromGrid, toGrid, out string failReason))
                        {
                            controller.UpdateAuthorization(toIndex); if (_authorizationFailures.TryGetValue(robot.Id, out var previousFailure)) { logAction?.Invoke($"[交通授权恢复] 机器人 #{robot.Id}: {previousFailure.FromGrid} -> {previousFailure.ToGrid} 已获授权。"); } _authorizationFailures.Remove(robot.Id);
                        }
                        else
                        {
                            _authorizationFailures[robot.Id] = new AuthorizationFailureDiagnostic { FromGrid = fromGrid, ToGrid = toGrid, Reason = failReason, BlockingRobotId = reservationManager.GetBlockingRobotId(robot.Id, fromGrid, toGrid) }; reservationManager.AccumulateWaitTime(robot.Id, fromGrid, dt, failReason);
                            if (!_authorizationFailureLogTimes.TryGetValue(robot.Id, out float lastLogTime) || simulationTime - lastLogTime >= 1f) { _authorizationFailureLogTimes[robot.Id] = simulationTime; logAction?.Invoke($"[交通授权受阻] 机器人 #{robot.Id}: {fromGrid} -> {toGrid}; 原因: {failReason}"); } break;
                        }
                    }
                }
            }
        }

        public void MaintainReservationProgressWatchdog(
            IReadOnlyList<SimulatedRobot> robots,
            IReadOnlyDictionary<int, MotionController> motionControllers,
            GridReservationManager reservationManager,
            SimulationConfig config,
            ISet<int> manualOverrideRobotIds,
            ISet<int> manualExitRobotIds,
            float simulationTime,
            Action<string> logAction)
        {
            // 回收未随确认栅格推进的远端预约，保留当前目标及其已确认安全通行段。
            // simulationTime: 当前物理仿真累计时间; logAction: 日志输出委托。
            if (robots == null || reservationManager == null) return;

            foreach (var robot in robots)
            {
                if ((manualOverrideRobotIds != null && manualOverrideRobotIds.Contains(robot.Id)) ||
                    (manualExitRobotIds != null && manualExitRobotIds.Contains(robot.Id))) continue;
                var controller = robot.Controller;
                if (controller == null || !controller.HasPath || controller.IsPathCompleted)
                {
                    _reservationProgressTimes.Remove(robot.Id);
                    _reservationProgressIndices.Remove(robot.Id);
                    continue;
                }

                if (!_reservationProgressIndices.TryGetValue(robot.Id, out int previousIndex) || previousIndex != controller.CurrentTargetIndex)
                {
                    _reservationProgressIndices[robot.Id] = controller.CurrentTargetIndex;
                    _reservationProgressTimes[robot.Id] = simulationTime;
                    continue;
                }

                if (controller.AuthorizedIndex <= controller.CurrentTargetIndex ||
                    robot.LinearVelocity > robot.Config.SpeedTolerance ||
                    Math.Abs(robot.AngularVelocity) > 0.05f) continue;
                float lastProgressTime = _reservationProgressTimes.TryGetValue(robot.Id, out float time) ? time : simulationTime;
                if (simulationTime - lastProgressTime < config.ReservationProgressTimeoutSeconds) continue;

                int retainedIndex = Math.Max(controller.CurrentTargetIndex, controller.AuthorizedIndex - 1);
                if (retainedIndex >= controller.AuthorizedIndex) continue;
                reservationManager.ReleaseAuthorizationsAfter(robot.Id, controller.CurrentPath, retainedIndex);
                controller.RevokeAuthorizationAfter(retainedIndex);
                _reservationProgressTimes[robot.Id] = simulationTime;
                _reservationProgressIndices[robot.Id] = controller.CurrentTargetIndex;
                logAction?.Invoke($"[预约进展看门狗] 机器人 #{robot.Id} 长时间未取得栅格确认，已回收远端预约并保留至路径索引 {retainedIndex}。");
            }
        }

        public void SynchronizeManualOverrideReservation(SimulatedRobot robot, GridReservationManager reservationManager)
        {
            // 将人工接管小车的资源占用同步到最新确认栅格。
            // robot: 当前处于人工接管状态的机器人实体。
            if (robot == null || reservationManager == null) return;
            if (!_manualOverrideConfirmedGrids.TryGetValue(robot.Id, out GridPoint previousGrid) || previousGrid != robot.ConfirmedGrid)
            {
                reservationManager.ReleaseRobotReservations(robot.Id, robot.ConfirmedGrid);
                _manualOverrideConfirmedGrids[robot.Id] = robot.ConfirmedGrid;
            }
        }

        public void RemoveManualOverride(int robotId)
        {
            // 移除机器人的手动接管确认网格记录。
            _manualOverrideConfirmedGrids.Remove(robotId);
        }

        public void SetManualExitStartConfirmedGrid(int robotId, GridPoint grid)
        {
            // 记录机器人退出手动接管时的起始确认网格。
            // grid: 退出接管时所在的离散栅格坐标。
            _manualExitStartConfirmedGrids[robotId] = grid;
        }

        public void RemoveManualExitStartConfirmedGrid(int robotId)
        {
            // 移除机器人退出手动接管的起始确认网格记录。
            _manualExitStartConfirmedGrids.Remove(robotId);
        }

        public void SynchronizeManualExitReservation(
            SimulatedRobot robot,
            IReadOnlyDictionary<int, MotionController> motionControllers,
            GridReservationManager reservationManager,
            GridMap map,
            ISet<int> manualExitAwaitingRobotIds,
            Action<int, GridPoint> onManualExitConfirmed,
            Action requestSnapshotPublish)
        {
            // 在退出人工控制后的归正阶段维持物理包络锁，直到归正锚点停稳。
            // manualExitAwaitingRobotIds: 等待归正确认的小车编号集合; onManualExitConfirmed: 退出人工模式对准完成的回调委托; requestSnapshotPublish: 请求发布最新快照的委托。
            if (robot == null || reservationManager == null || map == null) return;

            SynchronizePhysicalEnvelopeReservation(robot, reservationManager, map);
            var controller = robot.Controller;
            if (controller == null || !controller.IsPathCompleted || robot.MotionState != RobotMotionState.Stopped) return;
            reservationManager.ReleaseRobotReservations(robot.Id, robot.ConfirmedGrid);
            _manualExitStartConfirmedGrids.Remove(robot.Id);
            manualExitAwaitingRobotIds?.Remove(robot.Id);
            onManualExitConfirmed?.Invoke(robot.Id, robot.ConfirmedGrid);
            requestSnapshotPublish?.Invoke();
        }

        public void SynchronizePhysicalEnvelopeReservation(SimulatedRobot robot, GridReservationManager reservationManager, GridMap map)
        {
            // 以机器人实时物理位置更新其包络覆盖栅格占用。
            if (robot == null || reservationManager == null || map == null) return;

            var overlappingGrids = GridReservationManager.GetOverlappingGrids(robot.Position.X, robot.Position.Y, robot.Config.CollisionRadius, map.CellSizeMeters)
                .Where(grid => map.IsInside(grid) && !map.IsObstacle(grid))
                .ToList();
            reservationManager.ReleaseRobotReservations(robot.Id, robot.ConfirmedGrid);
            reservationManager.TryAcquireMultiGridOverlapLock(robot.Id, overlappingGrids, out _);
        }
    }
}
