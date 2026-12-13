using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Tasks;
using WarehouseGridSimulation.Core.Traffic;

namespace WarehouseGridSimulation.Core.App
{
    /// <summary>
    /// 仿真应用入口外观类。
    /// UI 仅通过该类发送控制意图并读取快照，不能直接访问引擎实体。
    /// </summary>
    public class SimulationApp : IDisposable
    {
        private SimulationEngine _engine;
        private long _engineGeneration;
        private bool _backgroundWorkerEnabled;
        private ThreeGridDelayReleaseMode _delayReleaseMode = ThreeGridDelayReleaseMode.RetainPreviousGridOnDestination;
        private bool _simulationTimeDispatchEnabled;
        private double _simulationTimeDispatchIntervalSeconds = 2.5;
        private double _nextSimulationTimeDispatchAt;
        private int _simulationTimeDispatchedCount;
        private int _simulationTimePickRoundRobinIndex;
        private int _simulationTimeDropRoundRobinIndex;

        public SimulationSessionManager SessionManager { get; } = new SimulationSessionManager();
        public FleetCoordinationService CoordinationService { get; } = new FleetCoordinationService();
        public ISortingTaskManager SortingTaskManager => _engine?.SortingTaskManager;

        public SimulationEngine Engine => _engine;
        public GridMap CurrentMap => _engine?.Map;
        public MapData CurrentMapData { get; private set; }
        public SimulationSnapshot CurrentSnapshot => _engine?.LatestSnapshot ?? _engine?.BuildSnapshot();
        public SimulationStatus Status => new SimulationStatus(
            _engine?.IsRunning ?? false,
            _engine?.IsPaused ?? false,
            _engine?.Config?.FixedDeltaTime ?? 0.1f,
            _engine?.Config?.RequestedSpeedMultiplier ?? 1f,
            _engine?.Config?.EffectiveSpeedMultiplier ?? 1f,
            _engine?.SpeedLimitReason ?? string.Empty,
            _engineGeneration);
        public IReadOnlyList<RobotSnapshot> Robots => CurrentSnapshot?.Robots ?? Array.Empty<RobotSnapshot>();
        public int? PrimaryRobotId => Robots.Count > 0 ? Robots[0].Id : null;

        public event Action<SimulationSnapshot> SnapshotUpdated;
        public event Action<string> LogEmitted;
        public event Action<RobotDestinationReachedEvent> RobotDestinationReached;
        public event Action<RobotPathPlanningCompletedEvent> RobotPathPlanningCompleted;
        public event Action<ManualOverrideExitConfirmedEvent> ManualOverrideExitConfirmed;
        public event Action<RobotRecoveryPlanningCompletedEvent> RobotRecoveryPlanningCompleted;
        public event Action TaskPoolUpdated;

        public SimulationApp()
        {
            // 加载默认地图并初始化仿真引擎。
            LoadDefaultMap();
        }

        public void LoadDefaultMap()
        {
            // 使用内置仓储地图重新初始化仿真引擎。
            var (map, data) = MapLoader.CreateDefaultWarehouseMap();
            InitializeEngineWithMap(map, data);
        }

        public void LoadMapFromJson(string json, string mapName = null)
        {
            // 使用指定 JSON 地图重新初始化仿真引擎。
            // json: 地图的 JSON 文本; mapName: 可选的覆盖地图名称。
            var (map, data) = MapLoader.LoadFromJson(json);
            if (!string.IsNullOrWhiteSpace(mapName))
            {
                map.Name = mapName;
                data.Name = mapName;
            }
            InitializeEngineWithMap(map, data);
        }

        private void InitializeEngineWithMap(GridMap map, MapData data)
        {
            // 创建新的引擎实例并重新转发应用级事件。
            // map: 用于创建引擎的网格地图；data: 地图及初始机器人的数据。
            _engine?.Dispose();
            CurrentMapData = data;
            _engineGeneration++;
            _engine = SessionManager.CreateEngineWithMap(map, data, _backgroundWorkerEnabled, _delayReleaseMode);
            _engine.SnapshotPublished += OnSnapshotPublished;
            _engine.SnapshotPublished += OnSimulationTimeDispatchSnapshotPublished;
            _engine.LogEmitted += OnLogEmitted;
            _engine.RobotDestinationReached += OnRobotDestinationReached;
            _engine.SortingCoordinator.NavigationRequested += OnSortingNavigationRequested;
            _engine.ManualOverrideExitConfirmed += OnManualOverrideExitConfirmed;
            _engine.PublishSnapshot();
        }

        private void OnSnapshotPublished(SimulationSnapshot snapshot)
        {
            // 将引擎快照事件转发给应用层订阅者。
            // snapshot: 引擎发布的权威状态快照。
            SnapshotUpdated?.Invoke(snapshot);
        }

        private void OnSimulationTimeDispatchSnapshotPublished(SimulationSnapshot snapshot)
        {
            // 按仿真时间间隔持续创建分拣任务，供容量快进实验使用。
            // snapshot: 刚发布的权威仿真状态快照。
            if (!_simulationTimeDispatchEnabled || CurrentMode != SimulationMode.Sorting || snapshot == null) return;
            if (snapshot.SimulationTime + 0.0001f < _nextSimulationTimeDispatchAt) return;

            var picks = CurrentMap?.PickStations.OrderBy(station => station.Id).ToList();
            var drops = CurrentMap?.DropStations.OrderBy(station => station.Id).ToList();
            if (picks == null || picks.Count == 0 || drops == null || drops.Count == 0) return;
            var pick = picks[_simulationTimePickRoundRobinIndex % picks.Count];
            var drop = drops[_simulationTimeDropRoundRobinIndex % drops.Count];
            if (pick.Id == drop.Id && drops.Count > 1)
            {
                _simulationTimeDropRoundRobinIndex++;
                drop = drops[_simulationTimeDropRoundRobinIndex % drops.Count];
            }
            string taskId = $"SIM-TIME-{_simulationTimeDispatchedCount + 1:D8}";
            _nextSimulationTimeDispatchAt += _simulationTimeDispatchIntervalSeconds;
            var result = HandleExternalCreateTask(pick.Name, drop.Name, taskId);
            if (result.Success)
            {
                _simulationTimeDispatchedCount++;
                _simulationTimePickRoundRobinIndex++;
                _simulationTimeDropRoundRobinIndex++;
            }
        }

        private void OnLogEmitted(string message)
        {
            // 将引擎日志事件转发给应用层订阅者。
            // message: 引擎生成的日志文本。
            LogEmitted?.Invoke(message);
        }

        private void OnSortingNavigationRequested(SortingNavigationRequest request)
        {
            // Requests asynchronous navigation for a core sorting queue decision.
            // request: Immutable return-to-waiting navigation instruction from the sorting coordinator.
            if (!StartMultiRobotNavigationForRobot(
                request.RobotId,
                request.Target,
                request.Planner,
                _engineGeneration,
                request.Constraint,
                completed => EnqueueSortingNavigationResult(completed),
                () => EnqueueSortingPlanningStarted(request.RobotId, request.RequestId, _engineGeneration),
                request.Constraint.Intent,
                request.RequestId))
            {
                _engine?.EnqueueCommand(() => _engine?.SortingCoordinator.ReportNavigationResult(request.RobotId, request.RequestId, false));
            }
        }

        private void EnqueueSortingPlanningStarted(int robotId, long requestId, long expectedGeneration)
        {
            // Queues the planning-start state transition for mutation on the physical simulation thread.
            // robotId: Robot whose return-path planning started; expectedGeneration: Engine generation captured by the request.
            var engine = _engine;
            if (engine == null || expectedGeneration != _engineGeneration) return;
            engine.EnqueueCommand(() =>
            {
                if (ReferenceEquals(engine, _engine) && expectedGeneration == _engineGeneration)
                {
                    engine.SortingCoordinator.MarkPlanningStarted(robotId, requestId);
                }
            });
        }

        private void EnqueueSortingNavigationResult(RobotPathPlanningCompletedEvent completed)
        {
            // Queues a sorting path result for mutation on the engine's physical simulation thread.
            // completed: Immutable planning result that must update coordinator state safely.
            var engine = _engine;
            if (engine == null || completed.EngineGeneration != _engineGeneration) return;
            engine.EnqueueCommand(() =>
            {
                if (!ReferenceEquals(engine, _engine) || completed.EngineGeneration != _engineGeneration) return;
                var diagnostic = engine.SortingCoordinator.GetReturnNavigationDiagnostic(completed.RobotId);
                double elapsedMilliseconds = diagnostic.RequestedWallClockTimeSeconds > 0
                    ? (System.Diagnostics.Stopwatch.GetTimestamp() / (double)System.Diagnostics.Stopwatch.Frequency - diagnostic.RequestedWallClockTimeSeconds) * 1000.0
                    : 0.0;
                engine.SortingCoordinator.ReportNavigationResult(completed.RobotId, completed.RequestId, completed.Success);
                string navigationLabel = completed.Intent == NavigationIntent.MoveToDrop ? "送货" : "返航";
                engine.Log(completed.Success
                    ? $"[{navigationLabel}规划完成] 机器人 #{completed.RobotId}: 目标 {completed.Target}，耗时 {elapsedMilliseconds:F0}ms。"
                    : $"[{navigationLabel}规划失败] 机器人 #{completed.RobotId}: 目标 {completed.Target}，耗时 {elapsedMilliseconds:F0}ms，类别: {completed.FailureKind}，原因: {completed.FailureReason ?? "未知"}。");
            });
        }

        private void ReportPathPlanningCompleted(RobotPathPlanningCompletedEvent completed, NavigationConstraint constraint, Action<RobotPathPlanningCompletedEvent> onCompleted)
        {
            // Publishes a completed path request and invokes any request-scoped completion callback.
            // completed: Immutable path-planning result; constraint: Constraint attached to the original request; onCompleted: Optional request-scoped completion callback.
            onCompleted?.Invoke(completed);
            RobotPathPlanningCompleted?.Invoke(completed);
        }

        private void OnRobotDestinationReached(SimulatedRobot robot, GridPoint reachedGrid)
        {
            // 将实体到站事件转换为应用层不可变事件。
            // robot: 已到达路径终点的机器人实体；reachedGrid: 已确认的终点栅格。
            if (robot != null) RobotDestinationReached?.Invoke(new RobotDestinationReachedEvent(_engineGeneration, robot.Id, reachedGrid));
        }

        private void OnManualOverrideExitConfirmed(int robotId, GridPoint confirmedGrid)
        {
            // 将人工控制退出后的扫描确认事件转发给应用层订阅者。
            // robotId：完成确认的机器人编号；confirmedGrid：新确认的栅格。
            ManualOverrideExitConfirmed?.Invoke(new ManualOverrideExitConfirmedEvent(_engineGeneration, robotId, confirmedGrid));
        }

        public void SetBackgroundWorkerEnabled(bool enabled)
        {
            // 设置后续启动或重置时是否使用后台物理线程。
            // enabled: 是否启用后台物理步进。
            _backgroundWorkerEnabled = enabled;
            if (_engine != null) _engine.Config.EnableBackgroundWorker = enabled;
        }

        public void Start() => _engine?.Start();
        public void Pause() => _engine?.Pause();
        public void Resume() => _engine?.Resume();
        public void Step() => _engine?.StepSingleTick();

        public void TogglePause()
        {
            // 按当前状态在暂停和继续之间切换。
            if (_engine == null) return;
            if (_engine.IsPaused) _engine.Resume(); else _engine.Pause();
        }

        public void Reset()
        {
            // 将当前地图和初始机器人恢复为新的仿真会话。
            if (CurrentMapData == null)
            {
                _engine?.Reset();
                return;
            }
            var (map, data) = MapLoader.LoadFromJson(System.Text.Json.JsonSerializer.Serialize(CurrentMapData));
            InitializeEngineWithMap(map, data);
            _engine.Log("仿真已完全重置至 30x30 初始地图与单机器人位姿");
        }

        public bool CreateTransportTask(int pickStationId, int dropStationId, int priority = 1)
        {
            // 创建指定取放站点之间的搬运任务。
            // pickStationId: 上货站点编号；dropStationId: 卸货站点编号；priority: 任务优先级。
            return SessionManager.CreateTransportTask(pickStationId, dropStationId, priority, _engine);
        }

        /// <summary>
        /// 处理外部 WES/HTTP 传入的搬运任务创建请求。
        public SimulationMode CurrentMode { get; set; } = SimulationMode.SingleRobot;

        /// <summary>
        /// 处理外部 WES/HTTP 传入的搬运任务创建请求。
        /// 【约束】仅在分拣模式 (SimulationMode.Sorting) 下才能接受 WES 任务派发。
        /// 遵循站点模糊查找规则（名称优先、ID 兜底）以及全局 TaskId 幂等规则。
        /// </summary>
        public (bool Success, ExternalTaskInfo Task, string ErrorMessage, bool IsConflict) HandleExternalCreateTask(
            string source,
            string destination,
            string taskId,
            int priority = 1)
        {
            var engine = _engine;
            if (engine == null)
            {
                return (false, null, "仿真引擎尚未就绪", false);
            }

            // 模式校验：只有处于分拣模式下才能接受 WES 任务派发
            if (CurrentMode != SimulationMode.Sorting)
            {
                string modeName = CurrentMode switch
                {
                    SimulationMode.SingleRobot => "单机模式",
                    SimulationMode.MultiRobot => "多机模式",
                    _ => CurrentMode.ToString()
                };
                return (false, null, $"当前 RCS 处于【{modeName}】，仅在【分拣模式】下才接受 WES 任务派发。请在 RCS 界面右上角模式选择中切换至【分拣模式】并启动分拣。", false);
            }

            var map = engine.Map;
            if (map == null)
            {
                return (false, null, "地图未就绪", false);
            }

            var pick = map.FindStation(source);
            if (pick == null)
            {
                return (false, null, $"未找到搬运起点站点: '{source}'", false);
            }

            var drop = map.FindStation(destination);
            if (drop == null)
            {
                return (false, null, $"未找到搬运终点站点: '{destination}'", false);
            }

            if (pick.Id == drop.Id)
            {
                return (false, null, $"搬运起点与终点不能相同 (站点: {pick.Name})", false);
            }

            // 分拣模式：将任务提交给分拣任务池 SortingTaskManager
            bool ok = engine.SortingTaskManager.TryCreateOrGetTask(
                pick,
                drop,
                taskId,
                priority,
                engine.SimulationTime,
                out var sortingSnapshot,
                out string conflictReason);

            if (!ok)
            {
                var existingInfo = sortingSnapshot != null ? new ExternalTaskInfo
                {
                    TaskId = sortingSnapshot.ExternalTaskId,
                    Source = sortingSnapshot.PickStationName,
                    Destination = sortingSnapshot.DropStationName,
                    Status = sortingSnapshot.ExternalStatus,
                    InternalStatus = sortingSnapshot.Status.ToString(),
                    AssignedRobotId = sortingSnapshot.AssignedRobotId,
                    FailureReason = sortingSnapshot.FailureReason
                } : null;
                return (false, existingInfo, conflictReason, true);
            }

            // 自动启动/唤醒物理仿真推进与分拣协调器，确保分拣机群立即开始排队出站与搬运
            if (!engine.IsRunning || engine.IsPaused)
            {
                engine.Start();
            }
            if (!engine.SortingCoordinator.IsEnabled)
            {
                engine.SortingCoordinator.SetNavigationPlanner(MultiAgentPlannerRegistry.Default);
                engine.SortingCoordinator.SetEnabled(true);
            }

            engine.EnqueueCommand(() =>
            {
                engine.Log($"[WES分拣任务] #{sortingSnapshot.ExternalTaskId}: [{pick.Name}] -> [{drop.Name}] 状态: {sortingSnapshot.Status}");
                engine.PublishSnapshot();
            });

            var taskInfo = new ExternalTaskInfo
            {
                TaskId = sortingSnapshot.ExternalTaskId,
                Source = sortingSnapshot.PickStationName,
                Destination = sortingSnapshot.DropStationName,
                Status = sortingSnapshot.ExternalStatus,
                InternalStatus = sortingSnapshot.Status.ToString(),
                AssignedRobotId = sortingSnapshot.AssignedRobotId,
                FailureReason = sortingSnapshot.FailureReason
            };

            TaskPoolUpdated?.Invoke();

            return (true, taskInfo, null, false);
        }

        /// <summary>
        /// 获取当前激活地图的所有有效站点（取货点、卸货点、等待区等）。
        /// 地图重载或切换后将自动返回新地图的最新站点集合。
        /// </summary>
        public IReadOnlyList<Station> GetCurrentStations()
        {
            return _engine?.Map?.Stations?.ToList() ?? (IReadOnlyList<Station>)Array.Empty<Station>();
        }

        /// <summary>
        /// 根据外部任务编号统一查询任务详情快照（优先查询分拣任务池，兜底查询常规搬运任务池）。
        /// </summary>
        public ExternalTaskInfo GetExternalTaskInfo(string taskId)
        {
            if (string.IsNullOrWhiteSpace(taskId) || _engine == null) return null;

            // 1. 优先查询分拣任务池
            var sortingTask = _engine.SortingTaskManager?.GetTaskByExternalId(taskId);
            if (sortingTask != null)
            {
                return new ExternalTaskInfo
                {
                    TaskId = sortingTask.ExternalTaskId,
                    Source = sortingTask.PickStationName,
                    Destination = sortingTask.DropStationName,
                    Status = sortingTask.ExternalStatus,
                    InternalStatus = sortingTask.Status.ToString(),
                    AssignedRobotId = sortingTask.AssignedRobotId,
                    FailureReason = sortingTask.FailureReason
                };
            }

            // 2. 兜底查询常规搬运任务池
            var regularTask = _engine.TaskManager?.GetTaskByExternalId(taskId);
            if (regularTask != null)
            {
                return new ExternalTaskInfo
                {
                    TaskId = regularTask.ExternalTaskId,
                    Source = regularTask.PickStation?.Name,
                    Destination = regularTask.DropStation?.Name,
                    Status = regularTask.ExternalStatus,
                    InternalStatus = regularTask.Status.ToString(),
                    AssignedRobotId = regularTask.AssignedRobotId,
                    FailureReason = regularTask.FailureReason
                };
            }

            return null;
        }

        /// <summary>
        /// 根据外部任务编号查询任务快照。
        /// </summary>
        public WarehouseTask GetExternalTask(string taskId)
        {
            return _engine?.TaskManager?.GetTaskByExternalId(taskId);
        }

        public bool CreateRandomTask()
        {
            // 使用随机上货和卸货站点创建搬运任务。
            return SessionManager.CreateRandomTask(_engine);
        }

        public bool IsRobotNavigating(int robotId)
        {
            // 查询指定机器人是否具有未完成的导航路径。
            // robotId: 机器人编号。
            var robot = Robots.FirstOrDefault(item => item.Id == robotId);
            return robot != null && robot.HasPath && !robot.IsPathCompleted;
        }

        public void SetDefaultPathPlanner(IPathPlanner planner)
        {
            // 设置单机导航默认使用的路径规划器。
            // planner: 要设定的路径规划器。
            if (planner != null && _engine != null) _engine.PathPlanner = planner;
        }

        public NavigationResult NavigateRobot(int robotId, GridPoint target, IPathPlanner customPlanner = null)
        {
            // 为指定机器人规划路径、装载路径并启动仿真。
            // robotId: 目标机器人编号；target: 目标栅格；customPlanner: 可选的路径规划器。
            return _engine == null ? NavigationResult.Fail("仿真引擎未就绪") : _engine.NavigateRobot(robotId, target, customPlanner);
        }

        public bool CancelNavigation(int robotId)
        {
            // 取消指定机器人的导航并执行安全制动。
            // robotId: 目标机器人编号。
            return _engine?.CancelNavigation(robotId) ?? false;
        }

        public bool ResetPrimaryRobotToInitialPose(out GridPoint initialGrid)
        {
            // 将首台机器人复位到地图定义的初始位姿。
            // initialGrid: 返回复位使用的初始栅格。
            return SessionManager.ResetPrimaryRobotToInitialPose(_engine, CurrentMap, CurrentMapData, out initialGrid);
        }

        public void UpdateAllRobotConfigs(Action<RobotConfig> update)
        {
            // 在应用门面内对当前所有机器人应用配置修改。
            // update: 作用于每个机器人配置的修改委托。
            if (update == null || _engine == null) return;
            foreach (var robot in _engine.Robots) update(robot.Config);
            _engine.PublishSnapshot();
        }

        public bool TryHitRobot(GridPoint grid, out int robotId)
        {
            // 根据点击栅格查询命中的机器人编号。
            // grid: 被点击的离散栅格。
            robotId = 0;
            float cellSize = CurrentMap?.CellSizeMeters ?? 0.55f;
            foreach (var robot in Robots)
            {
                if (robot.GridPosition == grid)
                {
                    robotId = robot.Id;
                    return true;
                }
                float dx = robot.Position.X - (grid.X + 0.5f) * cellSize;
                float dy = robot.Position.Y - (grid.Y + 0.5f) * cellSize;
                if (dx * dx + dy * dy <= cellSize * cellSize * 0.36f)
                {
                    robotId = robot.Id;
                    return true;
                }
            }
            return false;
        }

        public void ResetCollisionStatistics()
        {
            // 清空当前会话的碰撞统计信息。
            _engine?.ResetCollisionStats();
        }

        public void SetSimulationTimeDispatch(bool enabled, double intervalSeconds = 2.5)
        {
            // 启用或关闭按仿真时间自动投放分拣任务的容量测试模式。
            // enabled: 是否启用仿真时钟投放；intervalSeconds: 两次任务投放之间的仿真秒数。
            _simulationTimeDispatchEnabled = enabled;
            _simulationTimeDispatchIntervalSeconds = Math.Max(0.1, intervalSeconds);
            _nextSimulationTimeDispatchAt = (_engine?.SimulationTime ?? 0.0) + _simulationTimeDispatchIntervalSeconds;
            _simulationTimePickRoundRobinIndex = 0;
            _simulationTimeDropRoundRobinIndex = 0;
            if (!enabled) _simulationTimeDispatchedCount = 0;
        }

        public int SimulationTimeDispatchedCount => _simulationTimeDispatchedCount;

        public void SetSimulationSpeedMultiplier(float multiplier)
        {
            // 设置用户请求的仿真时间倍率，固定物理步长保持不变。
            // multiplier: 允许的 1×、2× 或 5×墙钟快进倍率。
            if (_engine == null) return;
            _engine.Config.RequestedSpeedMultiplier = multiplier is 1f or 2f or 5f ? multiplier : 1f;
            _engine.Config.EffectiveSpeedMultiplier = _engine.Config.RequestedSpeedMultiplier;
            _engine.PublishSnapshot();
        }

        public void SetDelayReleaseMode(ThreeGridDelayReleaseMode mode)
        {
            // 更新当前及后续引擎会话的终点资源释放策略。
            // mode: 目标到达后的资源释放模式。
            _delayReleaseMode = mode;
            if (_engine == null) return;
            _engine.Config.DelayReleaseMode = mode;
            _engine.ReservationManager.DelayReleaseMode = mode;
        }

        public bool DeployFleet(IReadOnlyList<RobotSpawn> spawns)
        {
            // 使用值对象描述的初始位姿部署新的机器人机群。
            // spawns: 每台机器人的编号、栅格和航向配置。
            return SessionManager.DeployFleet(spawns, _engine, CurrentMap);
        }

        public bool TryFindFreeGrid(out GridPoint freeGrid)
        {
            // 在当前地图中寻找一个非障碍物且未被机器人占用的空闲栅格。
            // freeGrid: 输出找到的空闲栅格坐标。
            freeGrid = default;
            if (CurrentMap == null || _engine == null) return false;

            // 优先检查未占用的作业/待命站点
            foreach (var st in CurrentMap.Stations)
            {
                if (!Robots.Any(r => r.GridPosition == st.Position))
                {
                    freeGrid = st.Position;
                    return true;
                }
            }

            // 遍历地图寻找空闲栅格 (带伪随机偏移增加分布自然度)
            int total = CurrentMap.Width * CurrentMap.Height;
            int startOffset = Random.Shared.Next(total);
            for (int i = 0; i < total; i++)
            {
                int idx = (startOffset + i) % total;
                var pt = new GridPoint(idx % CurrentMap.Width, idx / CurrentMap.Width);
                if (!CurrentMap.IsObstacle(pt) && !Robots.Any(r => r.GridPosition == pt))
                {
                    freeGrid = pt;
                    return true;
                }
            }
            return false;
        }

        public int? AddRobot(GridPoint grid, float heading = 0f, int? specifiedId = null)
        {
            // 在指定栅格添加新机器人并初始化其状态。
            // grid: 初始栅格坐标；heading: 初始航向弧度；specifiedId: 可选指定编号。
            if (_engine == null || CurrentMap == null) return null;
            int nextId = specifiedId ?? (Robots.Count > 0 ? Robots.Max(r => r.Id) + 1 : 1);
            if (Robots.Any(r => r.Id == nextId))
            {
                nextId = Robots.Max(r => r.Id) + 1;
            }
            var robot = new SimulatedRobot(nextId, grid, heading, CurrentMap.CellSizeMeters);
            _engine.AddRobot(robot);
            _engine.PublishSnapshot();
            return nextId;
        }

        public bool RemoveRobot(int robotId)
        {
            // 从当前仿真引擎移除指定编号的机器人。
            // robotId: 待移除的机器人编号。
            return _engine?.RemoveRobot(robotId) ?? false;
        }

        public MultiAgentPlanResult StartMultiRobotNavigation(IReadOnlyList<GridPoint> targets, IMultiAgentPathPlanner planner, MultiAgentPlanOptions options)
        {
            // 为当前机群规划并装载协同路径后启动仿真。
            // targets: 与当前机器人稳定顺序对应的目标栅格；planner: 多智能体规划器；options: 规划参数。
            return CoordinationService.StartMultiRobotNavigation(targets, planner, options, _engine, CurrentMap);
        }

        public bool IsNavigationPaused => _engine?.IsNavigationPaused ?? false;

        public void PauseNavigation()
        {
            // 暂停导航任务中所有机器人运动并平滑减速停稳，不清除任何路径或预约资源。
            _engine?.PauseNavigation();
        }

        public void ResumeNavigation()
        {
            // 恢复所有机器人按原规划路径继续行进。
            _engine?.ResumeNavigation();
        }

        public void StopMultiRobotNavigation()
        {
            // 暂停当前多机导航的物理推进。
            CoordinationService.StopMultiRobotNavigation(_engine);
        }

        public bool QueueRobotPath(int robotId, IReadOnlyList<GridPoint> path, long expectedGeneration, long expectedPathSessionVersion, Action<bool> onApplied = null)
        {
            // 将新路径安全排入指定引擎会话和路径版本的命令队列。
            // robotId：目标机器人编号；path：待装载路径；expectedGeneration：发起规划时捕获的引擎代次；expectedPathSessionVersion：发起规划时捕获的路径会话版本。
            return CoordinationService.QueueRobotPath(robotId, path, expectedGeneration, expectedPathSessionVersion, _engine, _engineGeneration, onApplied);
        }

        public bool StartMultiRobotNavigationForRobot(int robotId, GridPoint target, IMultiAgentPathPlanner planner, long expectedGeneration, NavigationConstraint constraint = null, Action<RobotPathPlanningCompletedEvent> onCompleted = null, Action onPlanningStarted = null, NavigationIntent intent = NavigationIntent.Normal, long requestId = 0)
        {
            // 在后台规划指定机器人的无尽模式后续航段。
            // robotId: 目标机器人编号；target: 下一个目标栅格；planner: 选用的多智能体规划器；expectedGeneration: 规划请求所属的引擎代次; customBlocked: 可选的自定义禁行过滤器。
            return CoordinationService.StartMultiRobotNavigationForRobot(
                robotId,
                target,
                planner,
                expectedGeneration,
                _engine,
                _engineGeneration,
                CurrentMap,
                evt => ReportPathPlanningCompleted(evt, constraint, onCompleted),
                constraint,
                onPlanningStarted,
                intent,
                requestId);
        }

        public bool RequestRecoveryPathToTarget(int robotId, GridPoint target, IMultiAgentPathPlanner planner, long expectedGeneration)
        {
            // 为完成手动退出确认的单台小车异步恢复至原目标路径。
            // robotId：要恢复自动导航的机器人编号；target：该车原目标栅格；planner：当前多机规划器；expectedGeneration：所属引擎代次。
            return CoordinationService.RequestRecoveryPathToTarget(
                robotId,
                target,
                planner,
                expectedGeneration,
                _engine,
                _engineGeneration,
                CurrentMap,
                evt => RobotRecoveryPlanningCompleted?.Invoke(evt));
        }

        public MultiAgentPlanResult PlanMultiAgentPaths(IReadOnlyList<AgentTask> tasks, MultiAgentPlanOptions options = null)
        {
            // 为调用方提供多智能体路径规划结果而不修改当前机器人路径。
            // tasks: 待规划的智能体任务；options: 规划参数。
            return CoordinationService.PlanMultiAgentPaths(tasks, options, _engine);
        }

        public bool EnterManualOverride(int robotId)
        {
            // 将指定机器人切换为人工接管状态。
            // robotId：要进入人工接管的机器人编号。
            return _engine?.EnterManualOverride(robotId) ?? false;
        }

        public bool ExitManualOverride(int robotId)
        {
            // 退出指定机器人的人工接管状态并执行制动。
            // robotId：要退出人工接管的机器人编号。
            return _engine?.ExitManualOverride(robotId) ?? false;
        }

        public bool IsManualOverrideActive(int robotId)
        {
            // 查询指定机器人是否处于人工接管状态。
            // robotId：要查询的机器人编号。
            return _engine?.IsManualOverrideActive(robotId) ?? false;
        }

        public bool IsManualExitAwaitingConfirmation(int robotId)
        {
            // 查询指定机器人是否正在等待退出人工控制后的栅格确认。
            // robotId：要查询的机器人编号。
            return _engine?.IsManualExitAwaitingConfirmation(robotId) ?? false;
        }

        public bool ManualDriveRobot(int robotId, ManualDriveAction action, bool active)
        {
            // 向指定机器人排队下发手动长按或制动信号。
            // robotId：受控机器人编号；action：手动控制动作；active：控制是否处于按下状态。
            return _engine?.QueueManualDriveCommand(robotId, action, active) ?? false;
        }

        public void MaintainManualDrive(int robotId, ManualDriveAction action)
        {
            // 手动长按期间仅确保引擎保持运行，不重复修改路径或机器人指令。
            // robotId：受控机器人编号；action：当前持续按住的手动动作。
            if (_engine == null) return;
            if (!_engine.IsRunning || _engine.IsPaused) _engine.Start();
        }

        public SimulationSnapshot RunHeadless(int tickCount)
        {
            // 在无界面环境中同步推进指定数量的仿真步。
            // tickCount: 要执行的固定步进数量。
            if (_engine == null) return null;
            SimulationSnapshot last = null;
            for (int index = 0; index < tickCount; index++) last = _engine.StepSingleTick();
            return last;
        }

        public void Dispose()
        {
            // 释放当前引擎及其后台物理线程资源。
            _engine?.Dispose();
        }
    }

    /// <summary>
    /// 表示用于部署机器人机群的不可变初始位姿。
    /// </summary>
    public readonly record struct RobotSpawn(int Id, GridPoint Grid, float Heading);
}
