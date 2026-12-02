using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Planning;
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
        private IMultiAgentPathPlanner _activePlanner;
        private bool _isEndlessMode;
        private int _lastSampledMinute;
        private int _lastCompletedCountAtMinute;
        private double _lastRetryTimestampSeconds;
        private double _lastRecoveryRetryTimestampSeconds;
        private readonly Dictionary<int, double> _nextRetryAllowedTime = new Dictionary<int, double>();
        private readonly Dictionary<int, int> _retryFailureCounts = new Dictionary<int, int>();

        public bool IsMultiNavigating { get; private set; }
        public int TotalGoalsReached { get; private set; }
        public double TaskEfficiencyPerMinute { get; private set; }
        public double NavElapsedTime => _navStopwatch.Elapsed.TotalSeconds;
        public IReadOnlyList<Point> MultiTargets { get { lock (_targetsLock) return _multiTargets.ToArray(); } }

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
                _nextRetryAllowedTime.Clear();
                _retryFailureCounts.Clear();
            }
            IsMultiNavigating = false;
            TotalGoalsReached = 0;
            TaskEfficiencyPerMinute = 0;
            _lastSampledMinute = 0;
            _lastCompletedCountAtMinute = 0;
            _lastRetryTimestampSeconds = 0;
            _lastRecoveryRetryTimestampSeconds = 0;
            _navStopwatch.Reset();
            _app.ResetCollisionStatistics();
        }

        public void GenerateRandomRobots(int count)
        {
            // 随机部署不重叠机群并分配对角目标。
            // count: 要部署的机器人数量。
            var map = _app.CurrentMap;
            if (map == null) return;
            ClearTargets();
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
            GenerateDiagonalTargets();
            PublishStatus($"机群: {spawns.Count}台 | 目标: {MultiTargets.Count}个 (就绪待命)", UiStatusTone.Success);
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
            _lastSampledMinute = 0;
            _lastCompletedCountAtMinute = 0;
            TaskEfficiencyPerMinute = 0;
            _navStopwatch.Restart();
            PublishStatus($"调度中: 采用 {selectedPlanner.Id} {(IsEndlessMode ? "无尽模式持续协同巡航" : "协同行进")} ({result.ElapsedMilliseconds}ms)", UiStatusTone.Info);
        }

        public void HandleStopMultiNavigation()
        {
            // 停止当前多机导航并暂停物理推进。
            IsMultiNavigating = false;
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
            }
        }

        public int GetCompletedTasksCount()
        {
            // 统计当前多机目标中已完成的数量。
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
            if (!IsMultiNavigating || _app.Robots.Count == 0) return;
            UpdateTaskEfficiency();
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
            IsMultiNavigating = false;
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
            // 在无尽模式下为到达终点的机器人规划下一段目标。
            // reached: 应用层发布的机器人到站事件。
            if (!IsMultiNavigating || !IsEndlessMode || reached.EngineGeneration != _app.Status.EngineGeneration) return;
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
            var usedTargets = new HashSet<GridPoint>(MultiTargets.Select(target => new GridPoint(target.X, target.Y)));
            usedTargets.Remove(currentGrid);
            var goal = FindDiagonalTarget(currentGrid, usedTargets, _app.CurrentMap);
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
            // 按整分钟周期更新多机任务效率统计。
            int minute = (int)(_navStopwatch.Elapsed.TotalSeconds / 60.0);
            if (minute <= _lastSampledMinute) return;
            int completed = GetCompletedTasksCount();
            TaskEfficiencyPerMinute = (double)(completed - _lastCompletedCountAtMinute) / (minute - _lastSampledMinute);
            _lastSampledMinute = minute;
            _lastCompletedCountAtMinute = completed;
        }

        private void PublishStatus(string text, UiStatusTone tone)
        {
            // 向抽象多机视图发布状态文本。
            // text: 状态文本；tone: 状态色调语义。
            _view.ShowStatus(new UiStatus(text, tone));
        }
    }
}
