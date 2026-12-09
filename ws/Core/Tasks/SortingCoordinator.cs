using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Traffic;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;

namespace WarehouseGridSimulation.Core.Tasks
{
    public enum SortingReturnNavigationState
    {
        None,
        NoAvailableWaitingGrid,
        Queued,
        Planning,
        ApplyingPath,
        Failed
    }

    public sealed record SortingReturnNavigationDiagnostic(
        SortingReturnNavigationState State,
        GridPoint? Target,
        double RequestedSimulationTime,
        double RequestedWallClockTimeSeconds,
        int AttemptCount,
        int PlanningQueueDepth,
        string LastFailureReason);

    public enum SortingNavigationFailureKind
    {
        None,
        QueueRejected,
        QueueExpired,
        PlannerFailed,
        PlannerTimedOut,
        PlannerException,
        PathLoadRejected,
        SessionSuperseded
    }

    public sealed record SortingNavigationRequest(
        long RequestId,
        int RobotId,
        GridPoint Target,
        NavigationConstraint Constraint,
        IMultiAgentPathPlanner Planner,
        int? TaskId);
    /// <summary>
    /// Coordinates sorting task state transitions on the fixed simulation clock.
    /// </summary>
    public interface ISortingCoordinator
    {
        void SetNavigationPlanner(IMultiAgentPathPlanner navigationPlanner);
        void SetEnabled(bool enabled);
        bool IsEnabled { get; }

        /// <summary>
        /// 是否允许系统后台自动无脑生成虚拟补单任务。默认关闭以严格与 WES 任务解耦（下发多少执行多少）。
        /// </summary>
        bool AutoGenerateTasksEnabled { get; set; }

        void EnsurePendingTasks(SimulationEngine engine, int targetPendingCount);
        void Tick(float dt, double simulationTime, IReadOnlyList<SimulatedRobot> robots);
        void DispatchQueueHead(SimulationEngine engine);
        void UpdateWaitingQueue(SimulationEngine engine);
        SortingReturnNavigationDiagnostic GetReturnNavigationDiagnostic(int robotId);
        event Action<SortingNavigationRequest> NavigationRequested;
        GridPoint? GetPendingReturnTarget(int robotId);
        int? GetAssignedReturnBlockId(int robotId);
        void ClearPendingReturn(int robotId);
        bool TrySettleRobotInWaitingZone(int robotId, SimulationEngine engine);
        void MarkPlanningStarted(int robotId, long requestId);
        void ReportNavigationResult(int robotId, long requestId, bool success);
    }

    /// <summary>
    /// Advances sorting station work and task phases independently of UI frame updates.
    /// </summary>
    public sealed class SortingCoordinator : ISortingCoordinator
    {
        private readonly ISortingTaskManager _taskManager;
        private long _nextNavigationRequestId;
        private IMultiAgentPathPlanner _navigationPlanner;
        private readonly Random _random = new Random(20261204);
        private WaitingZonePathRouter _router;
        private object _routerMap;
        private readonly HashSet<int> _pendingReturnRobots = new HashSet<int>();
        private readonly Dictionary<int, long> _pendingNavigationRequestIds = new Dictionary<int, long>();
        private readonly Dictionary<int, GridPoint> _pendingReturnTargets = new Dictionary<int, GridPoint>();
        private readonly Dictionary<int, int> _assignedReturnBlockIds = new Dictionary<int, int>();
        private readonly Dictionary<int, SortingReturnNavigationDiagnostic> _returnNavigationDiagnostics = new Dictionary<int, SortingReturnNavigationDiagnostic>();
        private readonly Dictionary<int, int> _navigationFailureCounts = new Dictionary<int, int>();
        private readonly Dictionary<int, double> _nextNavigationRetryWallClockTimes = new Dictionary<int, double>();

        public bool IsEnabled { get; private set; }
        public bool AutoGenerateTasksEnabled { get; set; } = false;

        public event Action<SortingNavigationRequest> NavigationRequested;

        public SortingCoordinator(ISortingTaskManager taskManager, IMultiAgentPathPlanner navigationPlanner = null)
        {
            // Initializes the coordinator with the sorting task lifecycle manager.
            // taskManager: Owns sorting tasks, dwell timers, and station locks; navigationPlanner: Planner used for sorting transition requests.
            _taskManager = taskManager ?? throw new ArgumentNullException(nameof(taskManager));
            _navigationPlanner = navigationPlanner ?? MultiAgentPlannerRegistry.Default;
        }

        public void SetNavigationPlanner(IMultiAgentPathPlanner navigationPlanner)
        {
            // Sets the planner used by future asynchronous sorting transition requests.
            // navigationPlanner: Planner selected by the application workflow.
            _navigationPlanner = navigationPlanner ?? MultiAgentPlannerRegistry.Default;
        }

        public void SetEnabled(bool enabled)
        {
            // Enables or disables fixed-tick sorting lifecycle and queue orchestration.
            // enabled: Whether the coordinator should execute sorting logic on engine ticks.
            IsEnabled = enabled;
            if (!enabled)
            {
                _pendingReturnRobots.Clear();
                _pendingNavigationRequestIds.Clear();
                _pendingReturnTargets.Clear();
                _assignedReturnBlockIds.Clear();
                _returnNavigationDiagnostics.Clear();
                _navigationFailureCounts.Clear();
                _nextNavigationRetryWallClockTimes.Clear();
            }
        }

        public GridPoint? GetPendingReturnTarget(int robotId)
        {
            // Returns the waiting-grid target reserved for an in-flight return request.
            // robotId: Robot whose pending return target is requested.
            return _pendingReturnTargets.TryGetValue(robotId, out var target) ? target : null;
        }

        public int? GetAssignedReturnBlockId(int robotId)
        {
            // 获取指定机器人当前返航阶段锁定的目标等待区块编号（若未锁定则返回 null）。
            // robotId: 目标机器人全局唯一编号。
            return _assignedReturnBlockIds.TryGetValue(robotId, out var blockId) ? blockId : null;
        }

        public void ClearPendingReturn(int robotId)
        {
            // 清理指定机器人的返航挂起标记、预留目标、锁定目标区块与诊断记录，防止跨任务状态泄漏。
            _pendingReturnRobots.Remove(robotId);
            _pendingReturnTargets.Remove(robotId);
            _assignedReturnBlockIds.Remove(robotId);
            _returnNavigationDiagnostics.Remove(robotId);
        }

        public bool TrySettleRobotInWaitingZone(int robotId, SimulationEngine engine)
        {
            // 在等待区内发生资源互锁死锁时，促使涉事返航车在当前所在等待格就地转正接单，并原子化化解在途车目标冲突。
            // robotId: 拟就地转正的机器人全局唯一编号; engine: 当前仿真引擎实例。
            if (engine == null) return false;
            var robot = engine.GetRobot(robotId);
            if (robot == null) return false;

            var router = GetRouter(engine);
            if (router == null || !router.IsInWaitingZone(robot.ConfirmedGrid)) return false;

            // 1. 状态就地转移：由返航中 (MovingToWait) 切入排队接单 (MovingToPick)
            robot.SortingStage = SortingTaskStatus.MovingToPick;
            robot.IsWaitingForTask = true;

            // 2. 装载直达上货口出站预计算路径 (初始授权为 0，小车保持静止绝对不提前自旋)
            var path = router.GetPrecomputedPathToPick(robot.ConfirmedGrid);
            engine.LoadRobotPathWithCentering(robot.Id, path, initialAuthorizedIndex: 0, constraint: new NavigationConstraint(NavigationIntent.MoveToPick));

            // 3. 释放自身锁定的区块与预留目标
            GridPoint settledGrid = robot.ConfirmedGrid;
            ClearPendingReturn(robotId);

            // 4. 【解决漏洞2：一坑二虎】：排查全场在途返航车，若有车将当前格视为预定目标，撤销并强制促使其重新选位
            foreach (var otherRobot in engine.Robots)
            {
                if (otherRobot.Id != robotId &&
                    otherRobot.SortingStage == SortingTaskStatus.MovingToWait &&
                    _pendingReturnTargets.TryGetValue(otherRobot.Id, out var target) &&
                    target == settledGrid)
                {
                    ClearPendingReturn(otherRobot.Id);
                    engine.Log($"[等待区目标置换] 机器人 #{otherRobot.Id} 预订的等待位 {settledGrid} 已被就地转正车 #{robotId} 入驻，自动触发重新选位改派。");
                }
            }

            engine.Log($"[等待区就地转正] 机器人 #{robotId} 在等待位 {settledGrid} 原地转正为待命排队车，死锁对峙成功瓦解。");
            return true;
        }

        public SortingReturnNavigationDiagnostic GetReturnNavigationDiagnostic(int robotId)
        {
            // Returns the latest return-to-waiting diagnostic for a robot.
            // robotId: Robot whose return-navigation diagnostic is requested.
            return _returnNavigationDiagnostics.TryGetValue(robotId, out var diagnostic)
                ? diagnostic
                : new SortingReturnNavigationDiagnostic(SortingReturnNavigationState.None, null, 0, 0, 0, 0, null);
        }

        public void MarkPlanningStarted(int robotId, long requestId)
        {
            // Marks a queued return request as actively being planned by the RCS dispatcher.
            // robotId: Robot whose return-path planning computation has started.
            if (!_pendingNavigationRequestIds.TryGetValue(robotId, out var currentRequestId) || currentRequestId != requestId) return;
            if (!_returnNavigationDiagnostics.TryGetValue(robotId, out var diagnostic)) return;
            _returnNavigationDiagnostics[robotId] = diagnostic with { State = SortingReturnNavigationState.Planning };
        }

        public void ReportNavigationResult(int robotId, long requestId, bool success)
        {
            // Records a navigation result, clears the matching request, and schedules a wall-clock retry after failure.
            // robotId: Robot whose request completed; requestId: Request identity; success: Whether its path was loaded.
            if (!_pendingNavigationRequestIds.TryGetValue(robotId, out var currentRequestId) || currentRequestId != requestId) return;
            _pendingNavigationRequestIds.Remove(robotId);
            if (success)
            {
                _navigationFailureCounts.Remove(robotId);
                _nextNavigationRetryWallClockTimes.Remove(robotId);
                if (_returnNavigationDiagnostics.TryGetValue(robotId, out var succeededReturn))
                {
                    _returnNavigationDiagnostics[robotId] = succeededReturn with { State = SortingReturnNavigationState.ApplyingPath, LastFailureReason = null };
                }
                return;
            }

            int failures = _navigationFailureCounts.TryGetValue(robotId, out var previousFailures) ? previousFailures + 1 : 1;
            _navigationFailureCounts[robotId] = failures;
            double delaySeconds = Math.Min(5.0, 0.25 * Math.Pow(2, failures - 1));
            _nextNavigationRetryWallClockTimes[robotId] = GetWallClockTimeSeconds() + delaySeconds;
            if (!_returnNavigationDiagnostics.TryGetValue(robotId, out var failedReturn)) return;

            _pendingReturnRobots.Remove(robotId);
            _pendingReturnTargets.Remove(robotId);
            _returnNavigationDiagnostics[robotId] = failedReturn with
            {
                State = SortingReturnNavigationState.Failed,
                Target = null,
                LastFailureReason = $"Path planning or path loading failed; retry in {delaySeconds:F2}s."
            };
        }

        public SortingTaskSnapshot EnsurePendingTask(WarehouseGridSimulation.Core.Map.GridMap map, double simulationTime)
        {
            // Creates one deterministic pending sorting task when the queue is empty.
            // map: Current warehouse map; simulationTime: Current simulation clock.
            if (!AutoGenerateTasksEnabled) return null;
            if (map == null || _taskManager.GetSnapshots().Any(task => task.Status == SortingTaskStatus.Pending)) return null;
            var pick = map.PickStations.FirstOrDefault();
            var drop = map.DropStations.OrderBy(station => station.Id).FirstOrDefault();
            if (pick == null || drop == null) return null;
            var cargo = (CargoType)_random.Next(0, 5);
            return _taskManager.Enqueue(pick, drop, cargo, $"SKU-{_random.Next(100, 999)}", 1, simulationTime);
        }

        public void UpdateWaitingQueue(SimulationEngine engine)
        {
            // Marks completed return robots as queued and requests paths for robots outside the waiting zone.
            // engine: Current simulation engine that owns robot and reservation state.
            if (!IsEnabled || engine?.Map == null) return;
            var router = GetRouter(engine);
            if (router == null) return;
            ConfigureStationAuthorization(engine, router);
            var occupied = new HashSet<GridPoint>(engine.Robots
                .Select(robot => robot.ConfirmedGrid)
                .Concat(_pendingReturnTargets.Values));

            foreach (var robot in engine.Robots.Where(robot => !robot.HasCargo && robot.CurrentTaskId == null && robot.SortingStage == SortingTaskStatus.MovingToWait))
            {
                if (router.IsInWaitingZone(robot.ConfirmedGrid) && robot.LinearVelocity <= robot.Config.SpeedTolerance && (!robot.Controller.HasPath || robot.Controller.IsPathCompleted))
                {
                    ClearPendingReturn(robot.Id);
                    robot.SortingStage = SortingTaskStatus.MovingToPick;
                    robot.IsWaitingForTask = true;
                    var path = router.GetPrecomputedPathToPick(robot.ConfirmedGrid);
                    engine.LoadRobotPathWithCentering(robot.Id, path, initialAuthorizedIndex: 0, constraint: new NavigationConstraint(NavigationIntent.MoveToPick));
                    continue;
                }

                if (robot.Controller.HasPath && !robot.Controller.IsPathCompleted) continue;
                if (_pendingReturnRobots.Contains(robot.Id) || !CanRetryNavigation(robot.Id)) continue;
                int? lockedBlockId = _assignedReturnBlockIds.TryGetValue(robot.Id, out int bId) ? bId : null;
                var target = router.FindBestWaitingGridForReturn(robot.ConfirmedGrid, occupied, _pendingReturnTargets.Values, lockedBlockId)
                             ?? (lockedBlockId == null ? router.FindBestAvailableWaitingGrid(occupied) : null);
                if (!target.HasValue)
                {
                    RecordNoAvailableWaitingGrid(engine, robot.Id);
                    continue;
                }
                var assignedBlock = router.GetBlockByGrid(target.Value);
                if (assignedBlock != null)
                {
                    _assignedReturnBlockIds[robot.Id] = assignedBlock.Id;
                }
                occupied.Add(target.Value);
                _pendingReturnRobots.Add(robot.Id);
                _pendingReturnTargets[robot.Id] = target.Value;
                long requestId = ++_nextNavigationRequestId;
                _pendingNavigationRequestIds[robot.Id] = requestId;
                RecordReturnNavigationQueued(engine, robot.Id, target.Value);

                var forbiddenGrids = new HashSet<GridPoint>(router.OutboundCorridorGrids);
                if (assignedBlock != null)
                {
                    forbiddenGrids.UnionWith(router.GetForbiddenGridsForBlock(assignedBlock.Id));
                }

                NavigationRequested?.Invoke(new SortingNavigationRequest(
                    requestId,
                    robot.Id,
                    target.Value,
                    new NavigationConstraint(NavigationIntent.ReturnToWaiting, forbiddenGrids),
                    _navigationPlanner,
                    null));
            }
        }

        public void DispatchQueueHead(SimulationEngine engine)
        {
            // Assigns the stopped waiting-zone exit robot to the next pending sorting task.
            // engine: Current simulation engine that owns the physical fleet and navigation state.
            if (!IsEnabled || engine?.Map == null) return;
            var router = GetRouter(engine);
            if (router == null) return;

            var pickStations = engine.Map.PickStations.ToList();
            if (pickStations.Count == 0) return;

            foreach (var pick in pickStations)
            {
                if (_taskManager.LockManager.IsStationLocked(pick.Id)) continue;

                var candidates = engine.Robots
                    .Where(item => item.SortingStage == SortingTaskStatus.MovingToPick && !item.HasCargo && item.CurrentTaskId == null)
                    .Where(item => router.IsExitGrid(item.ConfirmedGrid) &&
                                   (router.GetPickStationForExitGrid(item.ConfirmedGrid)?.Id == pick.Id || pickStations.Count == 1) &&
                                   item.LinearVelocity <= item.Config.SpeedTolerance)
                    .ToList();
                if (candidates.Count == 0) continue;

                // 队首分发综合仲裁：
                // 1. 距上货工位曼哈顿距离升序 (就近出站)
                // 2. 所属等待区块排队积压小车总数降序 (排队最多、拥堵最严重的区块优先泄洪，杜绝单侧大编号小车饿死)
                // 3. 在队首等待时间降序 (FIFO 公平防饥饿)
                // 4. 小车编号升序 (保底确定性)
                var robot = candidates
                    .OrderBy(item => item.ConfirmedGrid.ManhattanDistance(pick.Position))
                    .ThenByDescending(item =>
                    {
                        var block = router.GetBlockByGrid(item.ConfirmedGrid);
                        return block != null ? engine.Robots.Count(r => block.GridSet.Contains(r.ConfirmedGrid)) : 0;
                    })
                    .ThenByDescending(item => engine.ReservationManager?.GetRobotWaitTime(item.Id) ?? 0f)
                    .ThenBy(item => item.Id)
                    .FirstOrDefault();

                if (robot == null) continue;

                var task = _taskManager.TryAssignNext(robot.Id, engine.SimulationTime, pick.Id)
                           ?? (pickStations.Count == 1 ? _taskManager.TryAssignNext(robot.Id, engine.SimulationTime) : null);
                if (task == null || !_taskManager.LockManager.TryAcquireLock(pick.Id, robot.Id)) continue;

                _taskManager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, engine.SimulationTime);
                robot.IsWaitingForTask = false;
                robot.CurrentTaskId = task.TaskId;
                ClearPendingReturn(robot.Id);
                if (!robot.Controller.HasPath || robot.Controller.IsPathCompleted)
                {
                    var path = router.GetPrecomputedPathToPick(robot.ConfirmedGrid);
                    engine.LoadRobotPathWithCentering(robot.Id, path, initialAuthorizedIndex: 0, constraint: new NavigationConstraint(NavigationIntent.MoveToPick));
                }
                engine.Log($"[分拣任务派发] 任务 #{task.TaskId} 已分配给上货工位 [{pick.Name}] 队首机器人 #{robot.Id}。");
            }
        }

        public void EnsurePendingTasks(SimulationEngine engine, int targetPendingCount)
        {
            // Keeps a configured number of pending tasks available for the sorting queue.
            // engine: Current simulation engine; targetPendingCount: Minimum pending task count to maintain.
            if (!AutoGenerateTasksEnabled) return;
            if (engine?.Map == null || targetPendingCount <= 0) return;
            var pickStations = engine.Map.PickStations.ToList();
            var dropStations = engine.Map.DropStations.ToList();
            if (pickStations.Count == 0 || dropStations.Count == 0) return;

            int pendingCount = _taskManager.GetSnapshots().Count(task => task.Status == SortingTaskStatus.Pending);
            while (pendingCount < targetPendingCount)
            {
                var pick = pickStations[_random.Next(pickStations.Count)];
                var availableDrops = dropStations.Where(d => !_taskManager.LockManager.IsStationLocked(d.Id)).ToList();
                var drop = availableDrops.Count > 0
                    ? availableDrops[_random.Next(availableDrops.Count)]
                    : dropStations[_random.Next(dropStations.Count)];
                var cargo = (CargoType)_random.Next(0, 5);
                _taskManager.Enqueue(pick, drop, cargo, $"SKU-{(char)('A' + _random.Next(0, 26))}-{_random.Next(100, 999)}", 1, engine.SimulationTime);
                pendingCount++;
            }
        }

        public void Tick(float dt, double simulationTime, IReadOnlyList<SimulatedRobot> robots)
        {
            // Advances sorting task phases and station dwell timers once per physical simulation tick.
            // dt: Fixed physical tick duration; simulationTime: Current simulation clock; robots: Current robot fleet.
            if (!IsEnabled || robots == null) return;

            var taskSnapshots = _taskManager.GetSnapshots();
            var tasksByRobot = taskSnapshots
                .Where(task => task.AssignedRobotId.HasValue && task.Status != SortingTaskStatus.Completed && task.Status != SortingTaskStatus.Failed)
                .ToDictionary(task => task.AssignedRobotId.Value);

            foreach (var robot in robots)
            {
                // 工位离场锁释放核验：无条件执行，只要小车确认离开原工位，立刻释放对应工位独占锁
                _taskManager.CheckStationExitAndReleaseLock(robot);

                // 生命周期一致性自愈守卫：若小车已有任务、持有货物、或已进入 MovingToPick，旧返航挂起状态必须彻底清除
                if (robot.SortingStage != SortingTaskStatus.MovingToWait || robot.CurrentTaskId.HasValue || robot.HasCargo)
                {
                    ClearPendingReturn(robot.Id);
                }

                if (!tasksByRobot.TryGetValue(robot.Id, out var task)) continue;

                AdvanceArrivalPhase(task, robot, simulationTime);
                _taskManager.TickStationDwell(dt, robot, simulationTime);
            }

            var updatedTaskSnapshots = _taskManager.GetSnapshots();
            RequestDropNavigation(robots, updatedTaskSnapshots);

            foreach (var robot in robots)
            {
                if (!robot.CurrentTaskId.HasValue) continue;
                var completed = updatedTaskSnapshots.FirstOrDefault(task => task.TaskId == robot.CurrentTaskId.Value);
                if (completed != null && completed.Status == SortingTaskStatus.Completed && !robot.HasCargo)
                {
                    robot.CurrentTaskId = null;
                    robot.SortingStage = SortingTaskStatus.MovingToWait;
                    robot.IsWaitingForTask = false;
                    ClearPendingReturn(robot.Id);
                }
            }
        }

        private static double GetWallClockTimeSeconds()
        {
            // Returns monotonic wall-clock seconds for retry scheduling independent of simulation speed.
            return Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency;
        }

        private bool CanRetryNavigation(int robotId)
        {
            // Determines whether a failed navigation request has completed its wall-clock backoff.
            // robotId: Robot requesting another sorting navigation attempt.
            return !_nextNavigationRetryWallClockTimes.TryGetValue(robotId, out var nextRetry) || GetWallClockTimeSeconds() >= nextRetry;
        }

        private void RecordNoAvailableWaitingGrid(SimulationEngine engine, int robotId)
        {
            // Records a throttled diagnostic when a completed robot cannot reserve a waiting grid.
            // engine: Current simulation engine; robotId: Robot waiting to return from a station.
            var prior = GetReturnNavigationDiagnostic(robotId);
            var diagnostic = prior with
            {
                State = SortingReturnNavigationState.NoAvailableWaitingGrid,
                Target = null,
                RequestedSimulationTime = engine.SimulationTime,
                RequestedWallClockTimeSeconds = Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency,
                LastFailureReason = "No unoccupied waiting grid is available."
            };
            _returnNavigationDiagnostics[robotId] = diagnostic;
            if (prior.State != SortingReturnNavigationState.NoAvailableWaitingGrid)
            {
                engine.Log($"[返航无等待位] 机器人 #{robotId} 无法从当前工位返航：等待区所有栅格均被占用或预留。");
            }
        }

        private void RecordReturnNavigationQueued(SimulationEngine engine, int robotId, GridPoint target)
        {
            // Records the target and queue depth for a newly queued return-path request.
            // engine: Current simulation engine; robotId: Returning robot; target: Reserved waiting-grid target.
            var prior = GetReturnNavigationDiagnostic(robotId);
            int queueDepth = RcsPlanningDispatcher.Default.PendingQueueCount;
            _returnNavigationDiagnostics[robotId] = new SortingReturnNavigationDiagnostic(
                SortingReturnNavigationState.Queued,
                target,
                engine.SimulationTime,
                Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency,
                prior.AttemptCount + 1,
                queueDepth,
                null);
            engine.Log($"[返航规划排队] 机器人 #{robotId}: 目标 {target}，规划队列深度 {queueDepth}。");
        }

        private void ConfigureStationAuthorization(SimulationEngine engine, WaitingZonePathRouter router)
        {
            // Grants pick-grid entry only to the robot holding the corresponding station lock.
            // engine: Current simulation engine; router: Waiting-zone topology and pick-grid definition.
            var pickStations = engine.Map.PickStations.ToList();
            if (pickStations.Count == 0) return;
            var pickStationsByGrid = pickStations.ToDictionary(s => s.Position);
            engine.StationAuthorizationGuard = (robotId, grid) =>
            {
                if (pickStationsByGrid.TryGetValue(grid, out var pickStation))
                {
                    return _taskManager.LockManager.GetHoldingRobotId(pickStation.Id) == robotId;
                }
                return true;
            };
        }

        private void RequestDropNavigation(IReadOnlyList<SimulatedRobot> robots, IReadOnlyList<SortingTaskSnapshot> taskSnapshots)
        {
            // Requests a delivery path when loading completes and no active path remains.
            // robots: Current robot fleet; taskSnapshots: Sorting task states captured before the physical tick.
            foreach (var robot in robots)
            {
                if (robot.CurrentTaskId == null || !robot.HasCargo || _pendingNavigationRequestIds.ContainsKey(robot.Id) || !CanRetryNavigation(robot.Id) || (robot.Controller.HasPath && !robot.Controller.IsPathCompleted)) continue;
                var task = taskSnapshots.FirstOrDefault(item => item.TaskId == robot.CurrentTaskId.Value);
                if (task?.Status != SortingTaskStatus.MovingToDrop) continue;
                var router = _router;
                long requestId = ++_nextNavigationRequestId;
                _pendingNavigationRequestIds[robot.Id] = requestId;
                NavigationRequested?.Invoke(new SortingNavigationRequest(
                    requestId,
                    robot.Id,
                    task.DropPosition,
                    new NavigationConstraint(NavigationIntent.MoveToDrop, router?.WaitingGrids),
                    _navigationPlanner,
                    task.TaskId));
            }
        }

        private WaitingZonePathRouter GetRouter(SimulationEngine engine)
        {
            // Returns the waiting-zone routing policy cached for the active map.
            // engine: Current simulation engine that provides the active map.
            if (engine?.Map == null) return null;
            if (_router == null || !ReferenceEquals(_routerMap, engine.Map))
            {
                _router = new WaitingZonePathRouter(engine.Map);
                _routerMap = engine.Map;
            }
            return _router;
        }

        private void AdvanceArrivalPhase(SortingTaskSnapshot task, SimulatedRobot robot, double simulationTime)
        {
            // Enters loading or unloading only after the assigned robot confirms arrival and stops.
            // task: Active sorting task snapshot; robot: Robot assigned to the task.
            if (robot.LinearVelocity > robot.Config.SpeedTolerance || Math.Abs(robot.AngularVelocity) > 0.05f) return;

            if (task.Status == SortingTaskStatus.MovingToPick && robot.ConfirmedGrid == task.PickPosition)
            {
                _taskManager.Advance(task.TaskId, SortingTaskStatus.Loading, simulationTime);
            }
            else if (task.Status == SortingTaskStatus.MovingToDrop && robot.ConfirmedGrid == task.DropPosition)
            {
                _taskManager.Advance(task.TaskId, SortingTaskStatus.Unloading, simulationTime);
            }
        }
    }
}
