using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Robots;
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
        private ThreeGridDelayReleaseMode _delayReleaseMode = ThreeGridDelayReleaseMode.ReleaseAllExceptDestinationOnArrival;

        public SimulationEngine Engine => _engine;
        public GridMap CurrentMap => _engine?.Map;
        public MapData CurrentMapData { get; private set; }
        public SimulationSnapshot CurrentSnapshot => _engine?.LatestSnapshot ?? _engine?.BuildSnapshot();
        public SimulationStatus Status => new SimulationStatus(_engine?.IsRunning ?? false, _engine?.IsPaused ?? false, _engine?.Config?.FixedDeltaTime ?? 0.1f, _engineGeneration);
        public IReadOnlyList<RobotSnapshot> Robots => CurrentSnapshot?.Robots ?? Array.Empty<RobotSnapshot>();
        public int? PrimaryRobotId => Robots.Count > 0 ? Robots[0].Id : null;

        public event Action<SimulationSnapshot> SnapshotUpdated;
        public event Action<string> LogEmitted;
        public event Action<RobotDestinationReachedEvent> RobotDestinationReached;
        public event Action<RobotPathPlanningCompletedEvent> RobotPathPlanningCompleted;
        public event Action<ManualOverrideExitConfirmedEvent> ManualOverrideExitConfirmed;
        public event Action<RobotRecoveryPlanningCompletedEvent> RobotRecoveryPlanningCompleted;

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

        public void LoadMapFromJson(string json)
        {
            // 使用指定 JSON 地图重新初始化仿真引擎。
            // json: 地图的 JSON 文本。
            var (map, data) = MapLoader.LoadFromJson(json);
            InitializeEngineWithMap(map, data);
        }

        private void InitializeEngineWithMap(GridMap map, MapData data)
        {
            // 创建新的引擎实例并重新转发应用级事件。
            // map: 用于创建引擎的网格地图；data: 地图及初始机器人的数据。
            _engine?.Dispose();
            CurrentMapData = data;
            _engineGeneration++;
            _engine = new SimulationEngine(map, new SimulationConfig
            {
                EnableBackgroundWorker = _backgroundWorkerEnabled,
                DelayReleaseMode = _delayReleaseMode
            });
            _engine.SnapshotPublished += OnSnapshotPublished;
            _engine.LogEmitted += OnLogEmitted;
            _engine.RobotDestinationReached += OnRobotDestinationReached;
            _engine.ManualOverrideExitConfirmed += OnManualOverrideExitConfirmed;

            if (data.InitialRobots != null)
            {
                foreach (var robotData in data.InitialRobots)
                {
                    _engine.AddRobot(new SimulatedRobot(robotData.Id, new GridPoint(robotData.X, robotData.Y), ParseHeading(robotData.Orientation), map.CellSizeMeters));
                }
            }
            _engine.PublishSnapshot();
        }

        private static float ParseHeading(string orientation)
        {
            // 将地图方向文本转换为机器人初始弧度航向。
            // orientation: 地图数据中定义的方向文本。
            if (string.Equals(orientation, "Up", StringComparison.OrdinalIgnoreCase)) return -(float)Math.PI * 0.5f;
            if (string.Equals(orientation, "Right", StringComparison.OrdinalIgnoreCase)) return 0f;
            if (string.Equals(orientation, "Down", StringComparison.OrdinalIgnoreCase)) return (float)Math.PI * 0.5f;
            if (string.Equals(orientation, "Left", StringComparison.OrdinalIgnoreCase)) return (float)Math.PI;
            return 0f;
        }

        private void OnSnapshotPublished(SimulationSnapshot snapshot)
        {
            // 将引擎快照事件转发给应用层订阅者。
            // snapshot: 引擎发布的权威状态快照。
            SnapshotUpdated?.Invoke(snapshot);
        }

        private void OnLogEmitted(string message)
        {
            // 将引擎日志事件转发给应用层订阅者。
            // message: 引擎生成的日志文本。
            LogEmitted?.Invoke(message);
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
            if (_engine == null) return false;
            var pick = _engine.Map.GetStation(pickStationId);
            var drop = _engine.Map.GetStation(dropStationId);
            if (pick == null || drop == null)
            {
                _engine.Log($"[创建任务失败] 站点 ID 无效: Pick={pickStationId}, Drop={dropStationId}");
                return false;
            }
            var task = _engine.TaskManager.CreateTask(pick, drop, priority);
            _engine.Log($"创建搬运任务 #{task.Id}: [{pick.Name}] -> [{drop.Name}] (优先级 P{priority})");
            _engine.PublishSnapshot();
            return true;
        }

        public bool CreateRandomTask()
        {
            // 使用随机上货和卸货站点创建搬运任务。
            if (_engine == null) return false;
            var picks = _engine.Map.PickStations.ToList();
            var drops = _engine.Map.DropStations.ToList();
            if (picks.Count == 0 || drops.Count == 0) return false;
            var random = new Random();
            return CreateTransportTask(picks[random.Next(picks.Count)].Id, drops[random.Next(drops.Count)].Id, random.Next(1, 4));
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
            initialGrid = new GridPoint(CurrentMapData?.InitialRobots?.FirstOrDefault()?.X ?? 15, CurrentMapData?.InitialRobots?.FirstOrDefault()?.Y ?? 27);
            var robot = _engine?.Robots.FirstOrDefault();
            if (robot == null || CurrentMap == null) return false;
            _engine.CancelNavigation(robot.Id);
            float cellSize = CurrentMap.CellSizeMeters;
            robot.TeleportForReset(new Pose2D((initialGrid.X + 0.5f) * cellSize, (initialGrid.Y + 0.5f) * cellSize, -(float)Math.PI * 0.5f));
            _engine.ReservationManager.ReleaseRobotReservations(robot.Id, robot.ConfirmedGrid);
            _engine.PublishSnapshot();
            return true;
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
            if (_engine == null || CurrentMap == null) return false;
            var robots = spawns?.Select(spawn => new SimulatedRobot(spawn.Id, spawn.Grid, spawn.Heading, CurrentMap.CellSizeMeters)).ToList();
            _engine.SetRobots(robots);
            return true;
        }

        public MultiAgentPlanResult StartMultiRobotNavigation(IReadOnlyList<GridPoint> targets, IMultiAgentPathPlanner planner, MultiAgentPlanOptions options)
        {
            // 为当前机群规划并装载协同路径后启动仿真。
            // targets: 与当前机器人稳定顺序对应的目标栅格；planner: 多智能体规划器；options: 规划参数。
            if (_engine == null || targets == null || targets.Count == 0) return MultiAgentPlanResult.Fail("请先生成机群与目标点！");
            var robots = _engine.Robots;
            if (robots.Count == 0) return MultiAgentPlanResult.Fail("请先生成机群与目标点！");
            if (robots.Any(robot => _engine.IsManualOverrideActive(robot.Id) || _engine.IsManualExitAwaitingConfirmation(robot.Id)))
            {
                return MultiAgentPlanResult.Fail("存在人工控制中或等待栅格确认的机器人，请先完成退出手动控制后再执行多机协同规划。");
            }
            var selectedPlanner = planner ?? _engine.MultiAgentPathPlanner ?? MultiAgentPlannerRegistry.Default;
            var tasks = new List<AgentTask>();
            for (int index = 0; index < robots.Count && index < targets.Count; index++) tasks.Add(new AgentTask(robots[index].Id, robots[index].ConfirmedGrid, targets[index]));
            var result = selectedPlanner.Plan(CurrentMap, tasks, options ?? new MultiAgentPlanOptions());
            if (!result.Success || result.IsTimeout) return result;
            for (int index = 0; index < robots.Count && index < result.AgentPaths.Count; index++) _engine.LoadRobotPathWithCentering(robots[index].Id, result.AgentPaths[index], 0);
            _engine.Start();
            return result;
        }

        public void StopMultiRobotNavigation()
        {
            // 暂停当前多机导航的物理推进。
            _engine?.Pause();
        }

        public bool QueueRobotPath(int robotId, IReadOnlyList<GridPoint> path, long expectedGeneration, long expectedPathSessionVersion, Action<bool> onApplied = null)
        {
            // 将新路径安全排入指定引擎会话和路径版本的命令队列。
            // robotId：目标机器人编号；path：待装载路径；expectedGeneration：发起规划时捕获的引擎代次；expectedPathSessionVersion：发起规划时捕获的路径会话版本。
            var capturedEngine = _engine;
            if (capturedEngine == null || expectedGeneration != _engineGeneration || path == null || path.Count == 0)
            {
                onApplied?.Invoke(false);
                return false;
            }
            capturedEngine.EnqueueCommand(() =>
            {
                if (capturedEngine != _engine || expectedGeneration != _engineGeneration || capturedEngine.GetRobot(robotId) == null)
                {
                    onApplied?.Invoke(false);
                    return;
                }
                if (capturedEngine.IsManualOverrideActive(robotId) || capturedEngine.GetRobotPathSessionVersion(robotId) != expectedPathSessionVersion)
                {
                    onApplied?.Invoke(false);
                    return;
                }
                bool loaded = capturedEngine.LoadRobotPathWithCentering(robotId, path, 0);
                onApplied?.Invoke(loaded);
            });
            return true;
        }

        public bool StartMultiRobotNavigationForRobot(int robotId, GridPoint target, IMultiAgentPathPlanner planner, long expectedGeneration)
        {
            // 在后台规划指定机器人的无尽模式后续航段。
            // robotId: 目标机器人编号；target: 下一个目标栅格；planner: 选用的多智能体规划器；expectedGeneration: 规划请求所属的引擎代次。
            var capturedEngine = _engine;
            if (capturedEngine == null || expectedGeneration != _engineGeneration) return false;
            var robot = capturedEngine.GetRobot(robotId);
            if (robot == null) return false;
            long pathSessionVersion = capturedEngine.GetRobotPathSessionVersion(robotId);
            var startGrid = robot.ConfirmedGrid;
            var dynamicObstacles = capturedEngine.GetDynamicObstaclesForReplanning(robotId);
            var map = CurrentMap;
            Task.Run(() =>
            {
                var result = (planner ?? MultiAgentPlannerRegistry.Default).Plan(map, new List<AgentTask> { new AgentTask(robotId, startGrid, target) }, new MultiAgentPlanOptions
                {
                    TimeoutMilliseconds = 1500,
                    WhcaWindowK = 18,
                    EcbsSuboptimality = 1.30,
                    IsDynamicBlocked = point => dynamicObstacles.Contains(point)
                });
                if (result.Success && result.AgentPaths?.Count > 0)
                {
                    QueueRobotPath(robotId, result.AgentPaths[0], expectedGeneration, pathSessionVersion, loaded => RobotPathPlanningCompleted?.Invoke(new RobotPathPlanningCompletedEvent(expectedGeneration, robotId, target, loaded)));
                }
                else
                {
                    RobotPathPlanningCompleted?.Invoke(new RobotPathPlanningCompletedEvent(expectedGeneration, robotId, target, false));
                }
            });
            return true;
        }

        public bool RequestRecoveryPathToTarget(int robotId, GridPoint target, IMultiAgentPathPlanner planner, long expectedGeneration)
        {
            // 为完成手动退出确认的单台小车异步恢复至原目标路径。
            // robotId：要恢复自动导航的机器人编号；target：该车原目标栅格；planner：当前多机规划器；expectedGeneration：所属引擎代次。
            var capturedEngine = _engine;
            if (capturedEngine == null || expectedGeneration != _engineGeneration) return false;
            if (capturedEngine.IsManualOverrideActive(robotId) || capturedEngine.IsManualExitAwaitingConfirmation(robotId)) return false;
            var robot = capturedEngine.GetRobot(robotId);
            if (robot == null) return false;
            long pathSessionVersion = capturedEngine.GetRobotPathSessionVersion(robotId);
            var startGrid = robot.ConfirmedGrid;
            var dynamicObstacles = capturedEngine.GetDynamicObstaclesForReplanning(robotId);
            var map = CurrentMap;
            Task.Run(() =>
            {
                var result = (planner ?? MultiAgentPlannerRegistry.Default).Plan(map, new List<AgentTask> { new AgentTask(robotId, startGrid, target) }, new MultiAgentPlanOptions
                {
                    TimeoutMilliseconds = 1500,
                    WhcaWindowK = 18,
                    EcbsSuboptimality = 1.30,
                    IsDynamicBlocked = point => dynamicObstacles.Contains(point)
                });
                if (result.Success && result.AgentPaths?.Count > 0)
                {
                    QueueRobotPath(robotId, result.AgentPaths[0], expectedGeneration, pathSessionVersion, loaded => RobotRecoveryPlanningCompleted?.Invoke(new RobotRecoveryPlanningCompletedEvent(expectedGeneration, robotId, target, loaded)));
                }
                else
                {
                    RobotRecoveryPlanningCompleted?.Invoke(new RobotRecoveryPlanningCompletedEvent(expectedGeneration, robotId, target, false));
                }
            });
            return true;
        }

        public MultiAgentPlanResult PlanMultiAgentPaths(IReadOnlyList<AgentTask> tasks, MultiAgentPlanOptions options = null)
        {
            // 为调用方提供多智能体路径规划结果而不修改当前机器人路径。
            // tasks: 待规划的智能体任务；options: 规划参数。
            return _engine == null ? MultiAgentPlanResult.Fail("仿真引擎未就绪") : _engine.PlanMultiAgentPaths(tasks, options);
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
