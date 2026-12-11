using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Tasks;
using WarehouseGridSimulation.Core.Traffic;
using WarehouseGridSimulation.Skia.UI.Presentation;

namespace WarehouseGridSimulation.Skia.UI
{
    /// <summary>
    /// 多机调度协同交互呈现器。
    /// </summary>
    public sealed class MultiRobotPresenter : IDisposable
    {
        private readonly SimulationApp _app;
        private readonly IMultiRobotView _view;
        private readonly IUserNotificationSink _notifications;
        private readonly List<Point> _multiTargets = new List<Point>();
        private readonly object _targetsLock = new object();
        private readonly Stopwatch _navStopwatch = new Stopwatch();
        private readonly Random _random = new Random();
        private readonly HashSet<int> _reassigningRobots = new HashSet<int>();
        private readonly HashSet<int> _pendingReassignRobots = new HashSet<int>();
        private readonly HashSet<int> _pendingRecoveryRobots = new HashSet<int>();
        private readonly HashSet<int> _recoveryPlanningRobots = new HashSet<int>();
        private readonly HashSet<int> _sortingReturningRobots = new HashSet<int>();
        private readonly HashSet<int> _pendingWaitingPlanningRobots = new HashSet<int>();
        private readonly Dictionary<int, GridPoint> _sortingNavigatingToWaitingTargets = new Dictionary<int, GridPoint>();
        private WaitingZonePathRouter _waitingRouter;
        private GridMap _cachedRouterMap;
        private IMultiAgentPathPlanner _activePlanner;
        private bool _isEndlessMode;
        private double _lastRetryTimestampSeconds;
        private double _lastRecoveryRetryTimestampSeconds;
        private readonly Dictionary<int, double> _nextRetryAllowedTime = new Dictionary<int, double>();
        private readonly Dictionary<int, int> _retryFailureCounts = new Dictionary<int, int>();
        private readonly Dictionary<int, double> _waitingReturnPlanningCooldownUntil = new Dictionary<int, double>();
        private string _lastSortingDispatchDiagnostic;
        private double? _lastSortingSimulationTime;

        public bool IsMultiNavigating { get; private set; }
        public bool IsNavigatingPaused { get; private set; }
        public int TotalGoalsReached { get; private set; }
        public double TaskEfficiencyPerMinute { get; private set; }
        public double NavElapsedTime => _navStopwatch.Elapsed.TotalSeconds;
        public IReadOnlyList<Point> MultiTargets { get { lock (_targetsLock) return _multiTargets.ToArray(); } }
        public SimulationMode Mode { get; set; } = SimulationMode.MultiRobot;

        public bool IsEndlessMode
        {
            get => _isEndlessMode;
            set
            {
                _isEndlessMode = value;
                _app.SetDelayReleaseMode(value ? ThreeGridDelayReleaseMode.RetainPreviousGridOnDestination : ThreeGridDelayReleaseMode.ReleaseAllExceptDestinationOnArrival);
            }
        }

        public MultiRobotPresenter(SimulationApp app, IMultiRobotView view, IUserNotificationSink notifications)
        {
            // 初始化多机调度呈现器。
            // app: 仿真应用门面；view: 多机状态视图；notifications: 业务通知输出。
            _app = app ?? throw new ArgumentNullException(nameof(app));
            _view = view ?? throw new ArgumentNullException(nameof(view));
            _notifications = notifications ?? throw new ArgumentNullException(nameof(notifications));
            _app.RobotDestinationReached += OnRobotDestinationReached;
            _app.RobotPathPlanningCompleted += OnRobotPathPlanningCompleted;
            _app.ManualOverrideExitConfirmed += OnManualOverrideExitConfirmed;
            _app.RobotRecoveryPlanningCompleted += OnRobotRecoveryPlanningCompleted;
            IsEndlessMode = true;
        }

        public void ClearTargets()
        {
            // 清空多机目标、导航统计和碰撞统计。
            lock (_targetsLock)
            {
                _multiTargets.Clear();
                _reassigningRobots.Clear();
                _pendingReassignRobots.Clear();
                _pendingRecoveryRobots.Clear();
                _recoveryPlanningRobots.Clear();
                _sortingReturningRobots.Clear();
                _pendingWaitingPlanningRobots.Clear();
                _sortingNavigatingToWaitingTargets.Clear();
                _waitingReturnPlanningCooldownUntil.Clear();
                _nextRetryAllowedTime.Clear();
                _retryFailureCounts.Clear();
            }
            _waitingRouter = null;
            _cachedRouterMap = null;
            if (Mode == SimulationMode.Sorting) _app.Engine?.SortingCoordinator.SetEnabled(false);
            IsMultiNavigating = false;
            IsNavigatingPaused = false;
            TotalGoalsReached = 0;
            TaskEfficiencyPerMinute = 0;
            _lastRetryTimestampSeconds = 0;
            _lastRecoveryRetryTimestampSeconds = 0;
            _lastSortingSimulationTime = null;
            _navStopwatch.Reset();
            _app.ResumeNavigation();
            _app.ResetCollisionStatistics();
        }

        public void GenerateRandomRobots(int count)
        {
            // 部署机群并分配目标 (分拣模式下优先占满等待区，超出停在普通通行道；多机模式全图随机)。
            // count: 要部署的机器人数量。
            var map = _app.CurrentMap;
            if (map == null) return;
            ClearTargets();

            if (Mode == SimulationMode.Sorting)
            {
                DeploySortingFleet(count, map);
                return;
            }

            int totalCells = map.Width * map.Height;
            count = Math.Min(count, totalCells);
            var positions = new HashSet<int>();
            while (positions.Count < count)
            {
                int candidate = _random.Next(totalCells);
                var grid = new GridPoint(candidate % map.Width, candidate / map.Width);
                if (!map.IsObstacle(grid)) positions.Add(candidate);
            }
            var spawns = positions.Select((position, index) => new RobotSpawn(index + 1, new GridPoint(position % map.Width, position / map.Width), (float)(_random.Next(4) * Math.PI * 0.5f))).ToList();
            _app.DeployFleet(spawns);
            GenerateTargets();
            PublishStatus($"机群: {spawns.Count}台 | 目标: {MultiTargets.Count}个 (就绪待命)", UiStatusTone.Success);
        }

        private WaitingZonePathRouter GetWaitingRouter()
        {
            // 获取并缓存当前地图的等待区路径路由器。
            var map = _app.CurrentMap;
            if (map == null) return null;
            if (_cachedRouterMap != map || _waitingRouter == null)
            {
                if (map.WaitingStations.Any() && map.PickStations.Any())
                {
                    try
                    {
                        _waitingRouter = new WaitingZonePathRouter(map);
                        _cachedRouterMap = map;
                        if (_app.Engine != null)
                        {
                            var pickStations = map.PickStations.ToList();
                            var pickByGrid = pickStations.ToDictionary(s => s.Position);
                            _app.Engine.StationAuthorizationGuard = (robotId, toGrid) =>
                            {
                                if (pickByGrid.TryGetValue(toGrid, out var pickStation))
                                {
                                    return _app.SortingTaskManager.LockManager.GetHoldingRobotId(pickStation.Id) == robotId;
                                }
                                return true;
                            };
                        }
                    }
                    catch
                    {
                        _waitingRouter = null;
                    }
                }
            }
            return _waitingRouter;
        }

        private void DeploySortingFleet(int count, GridMap map)
        {
            // 在分拣模式下优先将机群部署在等待区栅格，超出数量时随机停泊在普通通行道路。
            // count: 拟部署的机器人数量；map: 当前仓储栅格地图。
            var router = GetWaitingRouter();
            var occupiedGrids = new HashSet<GridPoint>();
            var spawns = new List<RobotSpawn>();

            Func<GridPoint, float> resolveHeading = pt =>
            {
                if (router != null)
                {
                    var path = router.GetPrecomputedPathToPick(pt);
                    if (path != null && path.Count >= 2)
                    {
                        var next = path[1];
                        int dx = next.X - pt.X;
                        int dy = next.Y - pt.Y;
                        if (dx != 0 || dy != 0)
                        {
                            return (float)Math.Atan2(dy, dx);
                        }
                    }
                }
                return 0f;
            };

            Func<GridPoint, GridPoint, int> getStepCount = (pt, pick) =>
            {
                if (router != null)
                {
                    var path = router.GetPrecomputedPathToPick(pt);
                    if (path != null && path.Count > 0)
                    {
                        return path.Count;
                    }
                }
                return pt.ManhattanDistance(pick);
            };

            if (router != null && router.Blocks.Count > 0)
            {
                // 多等待区块平衡部署：按真实出站流水深度排序，优先紧凑填充各车道队首
                var blockQueues = router.Blocks
                    .Select(b => b.Grids
                        .OrderBy(g => getStepCount(g, b.PickGrid))
                        .ThenBy(g => g.ManhattanDistance(b.PickGrid))
                        .ToList())
                    .ToList();

                int maxBlockGrids = blockQueues.Max(q => q.Count);
                for (int round = 0; round < maxBlockGrids && spawns.Count < count; round++)
                {
                    for (int b = 0; b < blockQueues.Count && spawns.Count < count; b++)
                    {
                        if (round < blockQueues[b].Count)
                        {
                            var pt = blockQueues[b][round];
                            if (occupiedGrids.Add(pt))
                            {
                                spawns.Add(new RobotSpawn(spawns.Count + 1, pt, resolveHeading(pt)));
                            }
                        }
                    }
                }
            }
            else
            {
                var pickPos = router?.PickGrid ?? (map.PickStations.FirstOrDefault()?.Position ?? new GridPoint(0, 0));
                var waitingStations = map.WaitingStations
                    .OrderBy(s => getStepCount(s.Position, pickPos))
                    .ThenBy(s => s.Position.ManhattanDistance(pickPos))
                    .ToList();

                int waitDeployCount = Math.Min(count, waitingStations.Count);
                for (int i = 0; i < waitDeployCount; i++)
                {
                    var pt = waitingStations[i].Position;
                    occupiedGrids.Add(pt);
                    spawns.Add(new RobotSpawn(spawns.Count + 1, pt, resolveHeading(pt)));
                }
            }

            // 2. 若小车数量超出等待区总容量，其余小车随机停泊在地图中 (严格排除障碍物、上货区、卸货区与等待区)
            if (count > spawns.Count)
            {
                var prohibitedGrids = new HashSet<GridPoint>(map.Stations.Select(s => s.Position));
                foreach (var obs in map.Obstacles) prohibitedGrids.Add(obs);

                int totalCells = map.Width * map.Height;
                int maxAttempts = 10000;
                int attempts = 0;
                while (spawns.Count < count && attempts < maxAttempts)
                {
                    attempts++;
                    int candidate = _random.Next(totalCells);
                    var grid = new GridPoint(candidate % map.Width, candidate / map.Width);
                    if (!prohibitedGrids.Contains(grid) && !occupiedGrids.Contains(grid))
                    {
                        occupiedGrids.Add(grid);
                        spawns.Add(new RobotSpawn(spawns.Count + 1, grid, (float)(_random.Next(4) * Math.PI * 0.5f)));
                    }
                }
            }

            _app.DeployFleet(spawns);

            if (_app.Engine != null)
            {
                foreach (var r in _app.Engine.Robots)
                {
                    bool inWaiting = router != null && router.IsInWaitingZone(r.ConfirmedGrid);
                    r.IsWaitingForTask = inWaiting;
                    r.SortingStage = inWaiting ? SortingTaskStatus.MovingToPick : SortingTaskStatus.MovingToWait;
                    r.HasCargo = false;
                    r.CurrentTaskId = null;
                    if (inWaiting && router != null)
                    {
                        // 一次性直接装配直达上货工位的完整预计算固定路径，初始授权为 0 (由底层移动闭塞自然排队推进)
                        var fixedPath = router.GetPrecomputedPathToPick(r.ConfirmedGrid);
                        _app.Engine.LoadRobotPathWithCentering(r.Id, fixedPath, initialAuthorizedIndex: 0, constraint: new NavigationConstraint(NavigationIntent.MoveToPick));
                    }
                }
                _app.PauseNavigation();
            }

            IsMultiNavigating = false;
            IsNavigatingPaused = true;

            GenerateSortingTargets();
            PublishStatus($"分拣机群: {spawns.Count}台 | 等待区就绪: {spawns.Count(s => router?.IsInWaitingZone(s.Grid) == true)}台 (就绪待命)", UiStatusTone.Success);
        }

        public void GenerateTargets()
        {
            // 根据当前运行模式生成多机对角目标或分拣自适应工位目标。
            if (Mode == SimulationMode.Sorting)
            {
                GenerateSortingTargets();
            }
            else
            {
                GenerateDiagonalTargets();
            }
        }

        public void GenerateSortingTargets()
        {
            // 为分拣机群动态分配目标：等待任务状态小车保留在当前位，外部小车分配至最近空闲等待格。
            var map = _app.CurrentMap;
            if (map == null) return;

            var router = GetWaitingRouter();
            var robots = _app.Robots;

            lock (_targetsLock)
            {
                _multiTargets.Clear();
                var occupiedGrids = new HashSet<GridPoint>();

                for (int i = 0; i < robots.Count; i++)
                {
                    var r = robots[i];
                    GridPoint target;

                    if (r.IsWaitingForTask)
                    {
                        target = r.GridPosition;
                        occupiedGrids.Add(target);
                    }
                    else if (router != null)
                    {
                        var bestWaiting = router.FindBestAvailableWaitingGrid(occupiedGrids);
                        if (bestWaiting.HasValue)
                        {
                            target = bestWaiting.Value;
                            occupiedGrids.Add(target);
                        }
                        else
                        {
                            target = router.EntryGrid;
                        }
                    }
                    else
                    {
                        target = r.GridPosition;
                    }

                    _multiTargets.Add(new Point(target.X, target.Y));
                }
            }
        }

        public void GenerateDiagonalTargets()
        {
            // 为当前机群生成互不重复的对角目标。
            var map = _app.CurrentMap;
            if (map == null) return;
            lock (_targetsLock)
            {
                _multiTargets.Clear();
                var usedTargets = new HashSet<GridPoint>();
                foreach (var robot in _app.Robots)
                {
                    var target = FindDiagonalTarget(robot.GridPosition, usedTargets, map);
                    usedTargets.Add(target);
                    _multiTargets.Add(new Point(target.X, target.Y));
                }
            }
        }

        public void SyncTargetsWithRobots()
        {
            // 当机群中动态增删机器人时，同步刷新或补全对应目标点。
            var map = _app.CurrentMap;
            if (map == null) return;

            if (Mode == SimulationMode.Sorting)
            {
                GenerateSortingTargets();
                PublishStatus($"分拣机群: {_app.Robots.Count}台 | 目标: {MultiTargets.Count}个 (就绪待命)", UiStatusTone.Success);
                return;
            }

            lock (_targetsLock)
            {
                var usedTargets = new HashSet<GridPoint>(_multiTargets.Select(p => new GridPoint(p.X, p.Y)));
                while (_multiTargets.Count < _app.Robots.Count)
                {
                    int idx = _multiTargets.Count;
                    var robot = _app.Robots[idx];
                    var target = FindDiagonalTarget(robot.GridPosition, usedTargets, map);
                    usedTargets.Add(target);
                    _multiTargets.Add(new Point(target.X, target.Y));
                }
                while (_multiTargets.Count > _app.Robots.Count)
                {
                    _multiTargets.RemoveAt(_multiTargets.Count - 1);
                }
            }
            PublishStatus($"机群: {_app.Robots.Count}台 | 目标: {MultiTargets.Count}个 (就绪待命)", UiStatusTone.Success);
        }

        public int? AddSortingRobot()
        {
            // 在分拣模式下动态添加一台机器人：优先入驻等待区空闲格并装配流水线出站路径，若满载则降级部署在普通道路并标为返航待命。
            var map = _app.CurrentMap;
            if (map == null || _app.Engine == null) return null;

            var router = GetWaitingRouter();
            var occupied = new HashSet<GridPoint>(_app.Robots.Select(r => r.GridPosition));
            GridPoint spawnGrid = default;
            bool inWaitingZone = false;

            // 1. 优先在等待区寻找空闲格 (按离上货口距离/步长降序排序，优先在各车道队尾填充，维护紧凑队形)
            if (router != null && router.WaitingGrids.Count > 0)
            {
                var availableWaitingGrids = router.WaitingGrids
                    .Where(g => !occupied.Contains(g))
                    .OrderByDescending(g => router.GetPrecomputedPathToPick(g)?.Count ?? g.ManhattanDistance(router.PickGrid))
                    .ToList();

                if (availableWaitingGrids.Count > 0)
                {
                    spawnGrid = availableWaitingGrids[0];
                    inWaitingZone = true;
                }
            }

            // 2. 若等待区已满，在普通道路寻找空闲格 (严格排除所有作业站点与障碍物)
            if (!inWaitingZone)
            {
                var prohibited = new HashSet<GridPoint>(map.Stations.Select(s => s.Position));
                foreach (var obs in map.Obstacles) prohibited.Add(obs);

                int totalCells = map.Width * map.Height;
                int startOffset = Random.Shared.Next(totalCells);
                bool found = false;
                for (int i = 0; i < totalCells; i++)
                {
                    int idx = (startOffset + i) % totalCells;
                    var pt = new GridPoint(idx % map.Width, idx / map.Width);
                    if (!prohibited.Contains(pt) && !occupied.Contains(pt))
                    {
                        spawnGrid = pt;
                        found = true;
                        break;
                    }
                }
                if (!found) return null;
            }

            // 3. 计算初始朝向 (等待区根据出站路径下一跳自动预对齐)
            float heading = 0f;
            if (inWaitingZone && router != null)
            {
                var path = router.GetPrecomputedPathToPick(spawnGrid);
                if (path != null && path.Count >= 2)
                {
                    var next = path[1];
                    int dx = next.X - spawnGrid.X;
                    int dy = next.Y - spawnGrid.Y;
                    if (dx != 0 || dy != 0) heading = (float)Math.Atan2(dy, dx);
                }
            }

            // 4. 将新机器人加入仿真引擎
            int? newId = _app.AddRobot(spawnGrid, heading);
            if (!newId.HasValue) return null;

            var robot = _app.Engine.GetRobot(newId.Value);
            if (robot != null)
            {
                robot.HasCargo = false;
                robot.CurrentTaskId = null;
                if (inWaitingZone && router != null)
                {
                    // 在等待区内：就地进入排队待命状态，一次性装配直达上货工位的预计算出站固定路径 (初始授权为 0)
                    robot.IsWaitingForTask = true;
                    robot.SortingStage = SortingTaskStatus.MovingToPick;
                    var fixedPath = router.GetPrecomputedPathToPick(spawnGrid);
                    _app.Engine.LoadRobotPathWithCentering(robot.Id, fixedPath, initialAuthorizedIndex: 0, constraint: new NavigationConstraint(NavigationIntent.MoveToPick));
                }
                else
                {
                    // 在等待区外：标为返航中 (MovingToWait)，自动纳入 UpdateWaitingQueue 轮询调度返航入队
                    robot.IsWaitingForTask = false;
                    robot.SortingStage = SortingTaskStatus.MovingToWait;
                }
            }

            SyncTargetsWithRobots();
            return newId;
        }

        public void HandleStartMultiNavigation(IMultiAgentPathPlanner planner, MultiAgentPlanOptions options)
        {
            // 规划并启动当前机群的协同导航。
            // planner: 选定的多智能体规划器；options: 规划参数。
            if (_app.Robots.Count == 0 || MultiTargets.Count == 0)
            {
                _notifications.Show(new UiNotification("请先生成机群与目标点！", "提示", UiNotificationSeverity.Information));
                return;
            }
            var selectedPlanner = planner ?? MultiAgentPlannerRegistry.Default;
            PublishStatus($"正在使用 {selectedPlanner.Name} 规划无冲突路径...", UiStatusTone.Info);
            var targets = MultiTargets.Select(target => new GridPoint(target.X, target.Y)).ToList();
            var result = _app.StartMultiRobotNavigation(targets, selectedPlanner, options);
            if (!result.Success || result.IsTimeout)
            {
                PublishStatus($"任务失败: {result.Message}", UiStatusTone.Error);
                _notifications.Show(new UiNotification($"多机协同调度规划未成功！\n\n原因: {result.Message}\n求解耗时: {result.ElapsedMilliseconds} ms\n\n建议更换算法 (如 ECBS/WHCA*) 或重新随机生成机群分布。", "调度失败提示", UiNotificationSeverity.Warning));
                return;
            }
            _activePlanner = selectedPlanner;
            IsMultiNavigating = true;
            IsNavigatingPaused = false;
            TaskEfficiencyPerMinute = 0;
            _navStopwatch.Restart();
            _app.ResumeNavigation();
            PublishStatus($"调度中: 采用 {selectedPlanner.Id} {(IsEndlessMode ? "无尽模式持续协同巡航" : "协同行进")} ({result.ElapsedMilliseconds}ms)", UiStatusTone.Info);
        }

        public void HandleStartSortingNavigation(IMultiAgentPathPlanner planner, MultiAgentPlanOptions options)
        {
            // 启动分拣机群流水线调度与自适应工位出站推进。
            // planner: 选定的协同规划器; options: 规划参数。
            if (_app.Robots.Count == 0)
            {
                _notifications.Show(new UiNotification("请先部署分拣机群！", "提示", UiNotificationSeverity.Information));
                return;
            }

            var map = _app.CurrentMap;
            if (map == null || !map.PickStations.Any() || !map.WaitingStations.Any())
            {
                _notifications.Show(new UiNotification("当前地图未配置上货区或等待区，无法启动分拣！", "提示", UiNotificationSeverity.Warning));
                return;
            }

            var router = GetWaitingRouter();
            if (router == null)
            {
                _notifications.Show(new UiNotification("无法构建当前地图的等待区路径路由器！", "错误", UiNotificationSeverity.Warning));
                return;
            }

            var selectedPlanner = planner ?? MultiAgentPlannerRegistry.Default;
            _activePlanner = selectedPlanner;

            _app.Engine.SortingCoordinator.SetNavigationPlanner(selectedPlanner);
            _app.Engine.SortingCoordinator.SetEnabled(true);

            _app.SetDelayReleaseMode(ThreeGridDelayReleaseMode.ReleaseAllExceptDestinationOnArrival);
            IsMultiNavigating = true;
            IsNavigatingPaused = false;
            TaskEfficiencyPerMinute = 0;
            _navStopwatch.Restart();
            _lastSortingSimulationTime = _app.Engine?.SimulationTime;
            _app.ResumeNavigation();

            PublishStatus($"分拣调度已启动: 采用预计算固定路径流水线推进 (算法: {selectedPlanner.Name})", UiStatusTone.Success);
        }

        public void PauseNavigation()
        {
            // 暂停导航任务中所有机器人运动并平滑减速停稳，不清除任何路径或预约资源。
            if (!IsMultiNavigating || IsNavigatingPaused) return;
            IsNavigatingPaused = true;
            _lastSortingSimulationTime = null;
            _navStopwatch.Stop();
            _app.PauseNavigation();
            PublishStatus("分拣调度已暂停 (按原规划路线保持就绪)", UiStatusTone.Warning);
        }

        public void ResumeNavigation()
        {
            // 恢复所有机器人按原规划路线继续行进。
            if (!IsMultiNavigating || !IsNavigatingPaused) return;
            IsNavigatingPaused = false;
            _lastSortingSimulationTime = _app.Engine?.SimulationTime;
            _navStopwatch.Start();
            _app.ResumeNavigation();
            PublishStatus("分拣调度已恢复: 继续按原规划路线行进...", UiStatusTone.Info);
        }

        public void HandleStopMultiNavigation()
        {
            // 停止当前多机导航并暂停物理推进。
            if (Mode == SimulationMode.Sorting) _app.Engine?.SortingCoordinator.SetEnabled(false);
            IsMultiNavigating = false;
            IsNavigatingPaused = false;
            _lastSortingSimulationTime = null;
            _navStopwatch.Stop();
            _app.StopMultiRobotNavigation();
            PublishStatus($"多机调度已停止 (耗时 {_navStopwatch.Elapsed.TotalSeconds:F1}s)", UiStatusTone.Warning);
        }

        public void OnManualOverrideEntered(int robotId)
        {
            // 清理人工接管机器人遗留的无尽模式重派状态。
            // robotId：刚进入人工接管的机器人编号。
            lock (_targetsLock)
            {
                _reassigningRobots.Remove(robotId);
                _pendingReassignRobots.Remove(robotId);
                _pendingRecoveryRobots.Remove(robotId);
                _recoveryPlanningRobots.Remove(robotId);
                _pendingWaitingPlanningRobots.Remove(robotId);
                _waitingReturnPlanningCooldownUntil.Remove(robotId);
            }
        }

        public int GetCompletedTasksCount()
        {
            // 统计当前仿真模式下已完成的任务或目标总数。
            if (Mode == SimulationMode.Sorting)
            {
                return _app.SortingTaskManager?.GetSnapshots().Count(t => t.Status == SortingTaskStatus.Completed) ?? 0;
            }
            if (IsEndlessMode) return TotalGoalsReached;
            var robots = _app.Robots;
            var targets = MultiTargets;
            int completed = 0;
            for (int index = 0; index < robots.Count && index < targets.Count; index++)
            {
                if (robots[index].GridPosition.X == targets[index].X && robots[index].GridPosition.Y == targets[index].Y && robots[index].IsPathCompleted) completed++;
            }
            return completed;
        }

        public void UpdateTickState()
        {
            // 根据当前快照刷新多机运行统计与完成状态。
            if (_app.Robots.Count == 0) return;

            // 分拣模式下：若仿真引擎已启动运行，自动同步激活导航与秒表推进状态
            if (Mode == SimulationMode.Sorting && !IsMultiNavigating && _app.Status.IsRunning)
            {
                IsMultiNavigating = true;
                if (!_navStopwatch.IsRunning)
                {
                    _navStopwatch.Start();
                }
            }

            if (!IsMultiNavigating) return;
            if (IsNavigatingPaused)
            {
                PublishStatus("分拣调度已暂停 (按原规划路线保持就绪)", UiStatusTone.Warning);
                return;
            }

            if (Mode == SimulationMode.Sorting && _app.Engine != null)
            {
                _app.Engine.SortingCoordinator.SetEnabled(true);
                double now = _app.Engine.SimulationTime;
                float dt = 0f;
                if (_lastSortingSimulationTime.HasValue)
                {
                    double diff = now - _lastSortingSimulationTime.Value;
                    if (diff > 0.0)
                    {
                        dt = (float)diff;
                    }
                }
                _lastSortingSimulationTime = now;

                var router = GetWaitingRouter();

#if false
                // Legacy sorting orchestration moved to SortingCoordinator.
                // 1. 推进工位作业与停留计时 (2.0s 装货 / 2.0s 卸货，严格按物理时钟增量推进，若后台无新帧则不虚假累加)
                foreach (var robot in _app.Engine.Robots)
                {
                    var currentTask = _app.SortingTaskManager.GetSnapshots()
                        .FirstOrDefault(s => s.AssignedRobotId == robot.Id && s.Status != SortingTaskStatus.Completed && s.Status != SortingTaskStatus.Failed);

                    if (currentTask != null)
                    {

                        // 续程进站保障：若小车处于前往上货状态但尚未到达上货口，且当前已无有效路径（例如补位单步已走完停稳），装载直达上货口的进站路径
                        if (currentTask.Status == SortingTaskStatus.MovingToPick &&
                            robot.ConfirmedGrid != currentTask.PickPosition &&
                            (!robot.Controller.HasPath || robot.Controller.IsPathCompleted))
                        {
                            var pathToPick = router?.GetPrecomputedPathToPick(robot.ConfirmedGrid);
                            if (pathToPick != null && pathToPick.Count > 1)
                            {
                                _app.Engine.LoadRobotPathWithCentering(robot.Id, pathToPick, initialAuthorizedIndex: 0, constraint: new NavigationConstraint(NavigationIntent.MoveToPick));
                            }
                        }

                        // 装货满 2 秒完成：立即规划前往该任务指定的卸货工位 (严禁穿行等待区)
                        if (currentTask.Status == SortingTaskStatus.MovingToDrop && robot.HasCargo)
                        {
                            if (!robot.Controller.HasPath || robot.Controller.IsPathCompleted)
                            {
                                _app.StartMultiRobotNavigationForRobot(
                                    robot.Id,
                                    currentTask.DropPosition,
                                    _activePlanner ?? MultiAgentPlannerRegistry.Default,
                                    _app.Status.EngineGeneration,
                                    new NavigationConstraint(NavigationIntent.MoveToDrop, router?.WaitingGrids));
                            }
                        }
                    }
                }

                SyncSortingDynamicTargets(router);
                {
                    // 2. 针对空载、空闲且处于 MovingToWait 状态的小车：导航至等待区中距离上货口最近的空闲等待格
                    var idleExternalRobots = _app.Engine.Robots
                        .Where(r => !r.HasCargo && r.CurrentTaskId == null && r.SortingStage == SortingTaskStatus.MovingToWait)
                        .ToList();

                    var occupiedWaitingGrids = _app.Engine.Robots
                        .Select(r => r.ConfirmedGrid)
                        .Concat(_sortingNavigatingToWaitingTargets.Values)
                        .Where(g => router.IsInWaitingZone(g))
                        .Distinct()
                        .ToList();

                    foreach (var robot in idleExternalRobots)
                    {
                        if (router.IsInWaitingZone(robot.ConfirmedGrid) && robot.LinearVelocity <= 0.01f)
                        {
                            robot.SortingStage = SortingTaskStatus.MovingToPick;
                            robot.IsWaitingForTask = true;
                            _app.Engine?.SortingCoordinator?.ClearPendingReturn(robot.Id);
                            _sortingNavigatingToWaitingTargets.Remove(robot.Id);
                            _pendingWaitingPlanningRobots.Remove(robot.Id);
                            // 一次性直接装配直达上货工位的完整预计算固定路径，初始授权为 0 (由底层移动闭塞安全排队推进)
                            var fixedPath = router.GetPrecomputedPathToPick(robot.ConfirmedGrid);
                            _app.Engine.LoadRobotPathWithCentering(robot.Id, fixedPath, initialAuthorizedIndex: 0, constraint: new NavigationConstraint(NavigationIntent.MoveToPick));
                            continue;
                        }

                        // 异步规划挂起门禁：若该小车已处于后台异步寻路队列中，坚决跳过，绝不重复选点与派发
                        if (_pendingWaitingPlanningRobots.Contains(robot.Id))
                        {
                            continue;
                        }

                        // 规划失败退避保护：若该小车之前规划失败处于冷却期内，暂时跳过，杜绝高频重复触发跳变
                        if (_waitingReturnPlanningCooldownUntil.TryGetValue(robot.Id, out double cooldown) && now < cooldown)
                        {
                            continue;
                        }

                        if (!robot.Controller.HasPath || robot.Controller.IsPathCompleted)
                        {
                            var bestGrid = router.FindBestWaitingGridForReturn(robot.ConfirmedGrid, occupiedWaitingGrids) ?? router.FindBestAvailableWaitingGrid(occupiedWaitingGrids);
                            if (bestGrid.HasValue)
                            {
                                var targetGrid = bestGrid.Value;
                                _pendingWaitingPlanningRobots.Add(robot.Id);
                                _sortingNavigatingToWaitingTargets[robot.Id] = targetGrid;
                                occupiedWaitingGrids.Add(targetGrid);
                                _app.StartMultiRobotNavigationForRobot(
                                    robot.Id,
                                    targetGrid,
                                    _activePlanner ?? MultiAgentPlannerRegistry.Default,
                                    _app.Status.EngineGeneration,
                                    new NavigationConstraint(NavigationIntent.ReturnToWaiting, router.OutboundCorridorGrids));
                            }
                        }
                    }

                    // 3. 严格单一队首出站准入：只有处于 MovingToPick 状态、位于出站出口咽喉格并停稳的小车才允许接单并申请上货工位锁
                    if (!_app.SortingTaskManager.LockManager.IsStationLocked(pickStation.Id))
                    {
                        var candidateRobots = _app.Engine.Robots
                            .Where(r => r.SortingStage == SortingTaskStatus.MovingToPick &&
                                        !r.HasCargo && r.CurrentTaskId == null &&
                                        router.IsExitGrid(r.ConfirmedGrid) &&
                                        r.LinearVelocity <= r.Config.SpeedTolerance)
                            .OrderBy(r => r.ConfirmedGrid.ManhattanDistance(pickStation.Position))
                            .ThenBy(r => r.Id)
                            .ToList();

                        if (candidateRobots.Count == 0 && _app.SortingTaskManager.GetSnapshots().Any(s => s.Status == SortingTaskStatus.Pending))
                        {
                            LogSortingDispatchDiagnostic("[分拣派发等待] 存在待处理任务，但出站出口格暂无停稳就绪的队首候选机器人。");
                        }

                        if (candidateRobots.Count > 0)
                        {
                            var candidateRobot = candidateRobots.First();
                            var newTask = _app.SortingTaskManager.TryAssignNext(candidateRobot.Id, now);
                            if (newTask != null && _app.SortingTaskManager.LockManager.TryAcquireLock(pickStation.Id, candidateRobot.Id))
                            {
                                _app.SortingTaskManager.Advance(newTask.TaskId, SortingTaskStatus.MovingToPick, now);
                                candidateRobot.IsWaitingForTask = false;
                                candidateRobot.CurrentTaskId = newTask.TaskId;

                                // 队首车原本已持有直达上货口的完整固定路径；持有工位锁后无需重新装载，底层交通安全锁下一周期自动放行其驶入上货工位
                                if (!candidateRobot.Controller.HasPath || candidateRobot.Controller.IsPathCompleted)
                                {
                                    var fixedPath = router.GetPrecomputedPathToPick(candidateRobot.ConfirmedGrid);
                                    _app.Engine.LoadRobotPathWithCentering(candidateRobot.Id, fixedPath, initialAuthorizedIndex: 0, constraint: new NavigationConstraint(NavigationIntent.MoveToPick));
                                }
                                LogSortingDispatchDiagnostic($"[分拣任务派发] 任务 #{newTask.TaskId} 已分配给队首机器人 #{candidateRobot.Id}，小车持锁自然驶入上货工位。");
                            }
                        }
                    }
                    else
                    {
                        LogSortingDispatchDiagnostic($"[分拣派发等待] 上货工位 #{pickStation.Id} 仍由机器人 #{_app.SortingTaskManager.LockManager.GetHoldingRobotId(pickStation.Id)} 持锁。");
                    }
                }

#endif
                SyncSortingDynamicTargets(router);
            }

            UpdateTaskEfficiency();
            if (Mode == SimulationMode.Sorting)
            {
                // 分拣模式由任务池持续驱动流水作业，不按固定目标到达而终止
                return;
            }
            if (IsEndlessMode)
            {
                QueueRecoveryForStoppedRobots();
                RetryPendingReassignments();
                RetryPendingRecoveries();
                int recovering;
                lock (_targetsLock) recovering = _pendingRecoveryRobots.Count + _recoveryPlanningRobots.Count;
                PublishStatus($"无尽模式持续巡航中: {_app.Robots.Count}台机群 | 累计达成目标: {TotalGoalsReached}个 | 路径恢复中: {recovering}台 ({_navStopwatch.Elapsed.TotalSeconds:F1}s)", UiStatusTone.Info);
                return;
            }
            if (GetCompletedTasksCount() < Math.Min(_app.Robots.Count, MultiTargets.Count)) return;
            if (Mode == SimulationMode.Sorting) _app.Engine?.SortingCoordinator.SetEnabled(false);
            IsMultiNavigating = false;
            IsNavigatingPaused = false;
            _navStopwatch.Stop();
            PublishStatus($"全部机群已到达专属目标点！(耗时 {_navStopwatch.Elapsed.TotalSeconds:F1}s)", UiStatusTone.Success);
        }

        public void Dispose()
        {
            // 解除应用事件订阅并停止内部计时。
            _app.RobotDestinationReached -= OnRobotDestinationReached;
            _app.RobotPathPlanningCompleted -= OnRobotPathPlanningCompleted;
            _app.ManualOverrideExitConfirmed -= OnManualOverrideExitConfirmed;
            _app.RobotRecoveryPlanningCompleted -= OnRobotRecoveryPlanningCompleted;
            _navStopwatch.Stop();
        }

        private GridPoint FindDiagonalTarget(GridPoint robotGrid, ISet<GridPoint> usedTargets, WarehouseGridSimulation.Core.Map.GridMap map)
        {
            // 在机器人当前象限的对角区域查找未被占用的可行目标。
            // robotGrid: 机器人当前确认栅格；usedTargets: 已分配目标集合；map: 当前仓储地图。
            int midX = map.Width / 2;
            int midY = map.Height / 2;
            int minX = robotGrid.X < midX ? midX : 0;
            int maxX = robotGrid.X < midX ? map.Width - 1 : midX - 1;
            int minY = robotGrid.Y < midY ? midY : 0;
            int maxY = robotGrid.Y < midY ? map.Height - 1 : midY - 1;
            var candidates = new List<GridPoint>();
            var fallbacks = new List<GridPoint>();
            for (int x = minX; x <= maxX; x++)
            for (int y = minY; y <= maxY; y++)
            {
                var point = new GridPoint(x, y);
                if (map.IsObstacle(point) || (usedTargets?.Contains(point) ?? false)) continue;
                fallbacks.Add(point);
                if (Math.Abs(x - robotGrid.X) > 10 || Math.Abs(y - robotGrid.Y) > 10) candidates.Add(point);
            }
            if (candidates.Count > 0) return candidates[_random.Next(candidates.Count)];
            if (fallbacks.Count > 0) return fallbacks[_random.Next(fallbacks.Count)];
            return robotGrid;
        }

        private void OnManualOverrideExitConfirmed(ManualOverrideExitConfirmedEvent confirmed)
        {
            // 在手动退出完成扫描确认后，仅恢复该车到原多机目标的路径。
            // confirmed：应用层发布的人工退出扫描确认事件。
            if (!IsMultiNavigating || confirmed.EngineGeneration != _app.Status.EngineGeneration) return;
            int robotIndex = FindRobotIndex(confirmed.RobotId);
            var targets = MultiTargets;
            if (robotIndex < 0 || robotIndex >= targets.Count) return;
            var target = new GridPoint(targets[robotIndex].X, targets[robotIndex].Y);
            PublishStatus($"机器人 #{confirmed.RobotId} 已完成归正，正在恢复至原目标路径...", UiStatusTone.Info);
            if (!_app.RequestRecoveryPathToTarget(confirmed.RobotId, target, _activePlanner ?? MultiAgentPlannerRegistry.Default, confirmed.EngineGeneration))
            {
                PublishStatus($"机器人 #{confirmed.RobotId} 恢复原目标路径请求失败，已安全等待。", UiStatusTone.Warning);
            }
        }

        private void OnRobotRecoveryPlanningCompleted(RobotRecoveryPlanningCompletedEvent completed)
        {
            // 显示单车恢复原目标路径的异步规划结果并维护退避状态。
            // completed：应用层发布的恢复规划完成事件。
            if (completed.EngineGeneration != _app.Status.EngineGeneration) return;
            double now = _navStopwatch.Elapsed.TotalSeconds;
            lock (_targetsLock)
            {
                _recoveryPlanningRobots.Remove(completed.RobotId);
                if (completed.Success)
                {
                    _pendingRecoveryRobots.Remove(completed.RobotId);
                    _retryFailureCounts.Remove(completed.RobotId);
                    _nextRetryAllowedTime.Remove(completed.RobotId);
                }
                else
                {
                    _pendingRecoveryRobots.Add(completed.RobotId);
                    int failCount = _retryFailureCounts.TryGetValue(completed.RobotId, out int c) ? c + 1 : 1;
                    _retryFailureCounts[completed.RobotId] = failCount;
                    double backoff = Math.Min(1.0, 0.2 * failCount);
                    _nextRetryAllowedTime[completed.RobotId] = now + backoff;
                }
            }
            PublishStatus(
                completed.Success
                    ? $"机器人 #{completed.RobotId} 已恢复自动导航，继续前往原目标。"
                    : $"机器人 #{completed.RobotId} 恢复原目标路径失败，已安全等待。",
                completed.Success ? UiStatusTone.Success : UiStatusTone.Warning);
        }

        private int FindRobotIndex(int robotId)
        {
            // 返回指定机器人在当前稳定机群顺序中的索引。
            // robotId：要查找的机器人编号。
            var robots = _app.Robots;
            for (int index = 0; index < robots.Count; index++)
            {
                if (robots[index].Id == robotId) return index;
            }
            return -1;
        }

        private void OnRobotDestinationReached(RobotDestinationReachedEvent reached)
        {
            // 在无尽模式或分拣模式下为到达终点的机器人规划下一段目标。
            // reached: 应用层发布的机器人到站事件。
            if (!IsMultiNavigating || reached.EngineGeneration != _app.Status.EngineGeneration) return;

            if (Mode == SimulationMode.Sorting)
            {
                var simRobot = _app.Engine?.GetRobot(reached.RobotId);
                var activeTask = _app.SortingTaskManager.GetSnapshots()
                    .FirstOrDefault(s => s.AssignedRobotId == reached.RobotId &&
                                         s.Status != SortingTaskStatus.Completed &&
                                         s.Status != SortingTaskStatus.Failed);

                if (activeTask != null)
                {
                    // 到达上货区：切入 Loading 状态，原地停稳装货 2.0 秒，暂不派发新路径
                    if (activeTask.Status == SortingTaskStatus.MovingToPick && reached.ReachedGrid == activeTask.PickPosition)
                    {
                        _app.SortingTaskManager.Advance(activeTask.TaskId, SortingTaskStatus.Loading, _app.Engine?.SimulationTime ?? 0.0);
                        return;
                    }
                    // 到达卸货区：切入 Unloading 状态，原地停稳卸货 2.0 秒，暂不派发新路径
                    if (activeTask.Status == SortingTaskStatus.MovingToDrop && reached.ReachedGrid == activeTask.DropPosition)
                    {
                        _app.SortingTaskManager.Advance(activeTask.TaskId, SortingTaskStatus.Unloading, _app.Engine?.SimulationTime ?? 0.0);
                        return;
                    }
                }

                var router = GetWaitingRouter();
                if (router != null && router.IsInWaitingZone(reached.ReachedGrid))
                {
                    if (simRobot != null && !simRobot.HasCargo && simRobot.CurrentTaskId == null)
                    {
                        simRobot.SortingStage = SortingTaskStatus.MovingToPick;
                        simRobot.IsWaitingForTask = true;
                        _app.Engine?.SortingCoordinator?.ClearPendingReturn(reached.RobotId);
                        _sortingNavigatingToWaitingTargets.Remove(reached.RobotId);
                        _pendingWaitingPlanningRobots.Remove(reached.RobotId);
                        _waitingReturnPlanningCooldownUntil.Remove(reached.RobotId);
                        // 小车到达等待区网格停稳，一次性装配直达上货工位的完整固定路径，初始授权为 0 (底层移动闭塞自然排队推进)
                        var fixedPath = router.GetPrecomputedPathToPick(simRobot.ConfirmedGrid);
                        _app.Engine.LoadRobotPathWithCentering(simRobot.Id, fixedPath, initialAuthorizedIndex: 0, constraint: new NavigationConstraint(NavigationIntent.MoveToPick));
                        return;
                    }
                }

                return;
            }

            if (Mode == SimulationMode.Sorting) return;

            if (!IsEndlessMode) return;

            lock (_targetsLock)
            {
                if (_reassigningRobots.Contains(reached.RobotId)) return;
                _reassigningRobots.Add(reached.RobotId);
            }
            AssignNextTarget(reached.RobotId, reached.ReachedGrid);
        }

        private void AssignNextTarget(int robotId, GridPoint currentGrid)
        {
            // 为指定机器人生成下一个目标并请求安全装载路径。
            // robotId: 到达终点的机器人编号；currentGrid: 机器人到达的当前栅格。
            int robotIndex = -1;
            var robots = _app.Robots;
            for (int index = 0; index < robots.Count; index++) if (robots[index].Id == robotId) { robotIndex = index; break; }
            if (robotIndex < 0)
            {
                lock (_targetsLock) _reassigningRobots.Remove(robotId);
                return;
            }

            GridPoint goal;
            if (Mode == SimulationMode.Sorting)
            {
                goal = DetermineSortingNextTarget(robotId, currentGrid);
            }
            else
            {
                var usedTargets = new HashSet<GridPoint>(MultiTargets.Select(target => new GridPoint(target.X, target.Y)));
                usedTargets.Remove(currentGrid);
                goal = FindDiagonalTarget(currentGrid, usedTargets, _app.CurrentMap);
            }

            if (_app.StartMultiRobotNavigationForRobot(robotId, goal, _activePlanner ?? MultiAgentPlannerRegistry.Default, _app.Status.EngineGeneration))
            {
                lock (_targetsLock) _pendingReassignRobots.Remove(robotId);
                return;
            }
            lock (_targetsLock)
            {
                _pendingReassignRobots.Add(robotId);
                _reassigningRobots.Remove(robotId);
            }
        }

        private GridPoint DetermineSortingNextTarget(int robotId, GridPoint currentGrid)
        {
            // 纯动态读取地图站点与自适应拓扑规则以确定分拣小车下一个流转目标。
            // robotId: 到达目标的机器人编号；currentGrid: 机器人当前所在的栅格。
            var map = _app.CurrentMap;
            if (map == null) return currentGrid;

            AdaptiveWaitingZoneTopologyPolicy policy = null;
            if (map.WaitingStations.Any() && map.PickStations.Any())
            {
                try { policy = new AdaptiveWaitingZoneTopologyPolicy(map); } catch { }
            }

            var simRobot = _app.Engine?.GetRobot(robotId);
            bool hasCargo = simRobot?.HasCargo ?? false;

            // 1. 获取小车当前承载的活动分拣任务
            var activeTask = _app.SortingTaskManager.GetSnapshots()
                .FirstOrDefault(s => s.AssignedRobotId == robotId &&
                                     s.Status != SortingTaskStatus.Completed &&
                                     s.Status != SortingTaskStatus.Failed);

            if (activeTask != null)
            {
                if (hasCargo)
                {
                    // 已装货：目标动态为该任务指定的卸货工位
                    return activeTask.DropPosition;
                }

                if (activeTask.Status == SortingTaskStatus.Loading)
                {
                    return activeTask.DropPosition;
                }

                return activeTask.PickPosition;
            }

            // 无活动任务的小车原地待命，等待明确的调度指令，严禁自行乱走
            return currentGrid;
        }

        private void OnRobotPathPlanningCompleted(RobotPathPlanningCompletedEvent completed)
        {
            // 在异步路径规划完成后更新目标状态或加入自适应退避重试池。
            // completed: 应用层发布的规划完成结果。
            if (completed.EngineGeneration != _app.Status.EngineGeneration) return;
            int robotIndex = -1;
            var robots = _app.Robots;
            for (int index = 0; index < robots.Count; index++)
            {
                if (robots[index].Id == completed.RobotId)
                {
                    robotIndex = index;
                    break;
                }
            }
            double now = _navStopwatch.Elapsed.TotalSeconds;
            lock (_targetsLock)
            {
                _pendingWaitingPlanningRobots.Remove(completed.RobotId);
                if (completed.Success)
                {
                    _waitingReturnPlanningCooldownUntil.Remove(completed.RobotId);
                }
                else
                {
                    _sortingNavigatingToWaitingTargets.Remove(completed.RobotId);
                    _waitingReturnPlanningCooldownUntil[completed.RobotId] = now + 1.0;
                }

                if (completed.Success && robotIndex >= 0 && robotIndex < _multiTargets.Count)
                {
                    _multiTargets[robotIndex] = new Point(completed.Target.X, completed.Target.Y);
                    _pendingReassignRobots.Remove(completed.RobotId);
                    _retryFailureCounts.Remove(completed.RobotId);
                    _nextRetryAllowedTime.Remove(completed.RobotId);
                    TotalGoalsReached++;
                }
                else
                {
                    _pendingReassignRobots.Add(completed.RobotId);
                    int failCount = _retryFailureCounts.TryGetValue(completed.RobotId, out int c) ? c + 1 : 1;
                    _retryFailureCounts[completed.RobotId] = failCount;
                    double backoff = Math.Min(1.0, 0.2 * failCount);
                    _nextRetryAllowedTime[completed.RobotId] = now + backoff;
                }
                _reassigningRobots.Remove(completed.RobotId);
            }
        }

        private void RetryPendingReassignments()
        {
            // 以 1.0 秒节流周期和自适应退避重试受阻的无尽模式重分配，给物理路段预留充分移出时间。
            double now = _navStopwatch.Elapsed.TotalSeconds;
            if (now - _lastRetryTimestampSeconds < 1.0) return;
            _lastRetryTimestampSeconds = now;

            int[] readyRobots;
            lock (_targetsLock)
            {
                readyRobots = _pendingReassignRobots
                    .Where(id => !_reassigningRobots.Contains(id))
                    .Where(id => !_nextRetryAllowedTime.TryGetValue(id, out double t) || now >= t)
                    .Take(6)
                    .ToArray();
            }

            foreach (int robotId in readyRobots)
            {
                var robot = _app.Robots.FirstOrDefault(item => item.Id == robotId);
                if (robot != null)
                {
                    OnRobotDestinationReached(new RobotDestinationReachedEvent(_app.Status.EngineGeneration, robotId, robot.GridPosition));
                }
            }
        }

        private void RetryPendingRecoveries()
        {
            // 以 1.0 秒节流周期和自适应退避重试待恢复路径的小车。
            double now = _navStopwatch.Elapsed.TotalSeconds;
            if (now - _lastRecoveryRetryTimestampSeconds < 1.0) return;
            _lastRecoveryRetryTimestampSeconds = now;

            int[] readyRobots;
            lock (_targetsLock)
            {
                readyRobots = _pendingRecoveryRobots
                    .Where(id => !_recoveryPlanningRobots.Contains(id))
                    .Where(id => !_nextRetryAllowedTime.TryGetValue(id, out double t) || now >= t)
                    .Take(6)
                    .ToArray();
            }

            foreach (int robotId in readyRobots)
            {
                int index = FindRobotIndex(robotId);
                var targets = MultiTargets;
                if (index < 0 || index >= targets.Count) continue;
                lock (_targetsLock) _recoveryPlanningRobots.Add(robotId);
                var target = new GridPoint(targets[index].X, targets[index].Y);
                if (!_app.RequestRecoveryPathToTarget(robotId, target, _activePlanner ?? MultiAgentPlannerRegistry.Default, _app.Status.EngineGeneration))
                {
                    lock (_targetsLock) _recoveryPlanningRobots.Remove(robotId);
                }
            }
        }

        private void QueueRecovery(int robotId)
        {
            lock (_targetsLock) _pendingRecoveryRobots.Add(robotId);
        }

        private void QueueRecoveryForStoppedRobots()
        {
            var robots = _app.Robots;
            var targets = MultiTargets;
            for (int index = 0; index < robots.Count && index < targets.Count; index++)
            {
                var robot = robots[index];
                bool arrived = robot.GridPosition.X == targets[index].X && robot.GridPosition.Y == targets[index].Y;
                if (!arrived && !robot.HasPath && !robot.IsManualOverrideActive && !robot.IsManualExitAwaitingConfirmation) QueueRecovery(robot.Id);
            }
        }

        private void UpdateTaskEfficiency()
        {
            // 实时动态计算全周期平均每分钟完成任务数与分钟级调度作业效率。
            int completed = GetCompletedTasksCount();
            double elapsed = _app.Engine?.SimulationTime ?? _navStopwatch.Elapsed.TotalSeconds;

            if (elapsed >= 3.0)
            {
                TaskEfficiencyPerMinute = (completed * 60.0) / elapsed;
            }
            else
            {
                TaskEfficiencyPerMinute = 0.0;
            }
        }

        private void LogSortingDispatchDiagnostic(string message) { if (_lastSortingDispatchDiagnostic == message) return; _lastSortingDispatchDiagnostic = message; _app.Engine?.Log(message); } private void PublishStatus(string text, UiStatusTone tone)
        {
            // 向抽象多机视图发布状态文本。
            // text: 状态文本；tone: 状态色调语义。
            _view.ShowStatus(new UiStatus(text, tone));
        }

        private void SyncSortingDynamicTargets(WaitingZonePathRouter router)
        {
            // 实时动态同步分拣机群各小车的当前真实目标到 MultiTargets 列表。
            // router: 等待区固定路径路由器。
            var map = _app.CurrentMap;
            if (map == null) return;
            var robots = _app.Robots;

            lock (_targetsLock)
            {
                while (_multiTargets.Count < robots.Count)
                {
                    _multiTargets.Add(new Point(0, 0));
                }

                for (int i = 0; i < robots.Count; i++)
                {
                    var r = robots[i];
                    GridPoint target = r.GridPosition;

                    var task = _app.SortingTaskManager.GetSnapshots()
                        .FirstOrDefault(s => s.AssignedRobotId == r.Id &&
                                             s.Status != SortingTaskStatus.Completed &&
                                             s.Status != SortingTaskStatus.Failed);

                    if (task != null)
                    {
                        if (r.HasCargo || task.Status == SortingTaskStatus.MovingToDrop || task.Status == SortingTaskStatus.Unloading)
                        {
                            target = task.DropPosition;
                        }
                        else
                        {
                            target = task.PickPosition;
                        }
                    }
                    else if (r.SortingStage == SortingTaskStatus.MovingToWait)
                    {
                        // 返航小车：优先从协调器中获取锁定的在途返航车位，次选快照预留目标或整段返航路径终点
                        var coordinatorTarget = _app.Engine?.SortingCoordinator?.GetPendingReturnTarget(r.Id);
                        if (coordinatorTarget.HasValue)
                        {
                            target = coordinatorTarget.Value;
                        }
                        else if (r.PendingReturnTarget.HasValue)
                        {
                            target = r.PendingReturnTarget.Value;
                        }
                        else if (r.CurrentPath != null && r.CurrentPath.Count > 0)
                        {
                            target = r.CurrentPath[^1];
                        }
                        else if (router != null)
                        {
                            target = router.EntryGrid;
                        }
                    }
                    else if (r.IsWaitingForTask)
                    {
                        target = r.GridPosition;
                    }
                    else if (r.TargetGrid.HasValue)
                    {
                        target = r.TargetGrid.Value;
                    }
                    else if (router != null)
                    {
                        target = router.EntryGrid;
                    }

                    _multiTargets[i] = new Point(target.X, target.Y);
                }
            }
        }
    }
}
