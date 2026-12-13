using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using WarehouseGridSimulation.Core.Collision;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Motion;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Tasks;
using WarehouseGridSimulation.Core.Traffic;

namespace WarehouseGridSimulation.Core.Engine
{
    /// <summary>
    /// 仿真核心引擎 (SimulationEngine)。
    /// 统一驱动所有机器人与系统组件，严格按时序闭环推进。
    /// 核心不能依赖 SkiaSharp 或任何窗口控件。
    /// </summary>
    public class SimulationEngine : IDisposable
    {
        public SimulationConfig Config { get; }
        public GridMap Map { get; private set; }
        public TaskManager TaskManager { get; }
        public ISortingTaskManager SortingTaskManager { get; }
        public ISortingCoordinator SortingCoordinator { get; }
        public IPathPlanner PathPlanner { get; set; }
        public IMultiAgentPathPlanner MultiAgentPathPlanner { get; set; }
        public GridReservationManager ReservationManager { get; }
        public CollisionDetector CollisionDetector { get; }
        public DeadlockManager DeadlockManager { get; }
        public DeadlockDiagnosticReport LatestDeadlockReport { get; private set; }
        public IDeadlockResolver DeadlockResolver { get; set; } = new HierarchicalDeadlockResolver();
        public TrafficCoordinator TrafficCoordinator { get; } = new TrafficCoordinator();
        public Func<int, GridPoint, bool> StationAuthorizationGuard { get; set; }
        public RobotManager RobotManager { get; } = new RobotManager();
        public NavigationService NavigationService { get; } = new NavigationService();
        public ManualControlService ManualControlService { get; } = new ManualControlService();
        private WaitingZonePathRouter _waitingRouter;
        public WaitingZonePathRouter WaitingRouter
        {
            get
            {
                if (_waitingRouter == null && Map?.WaitingStations?.Any() == true && Map?.PickStations?.Any() == true)
                {
                    try { _waitingRouter = new WaitingZonePathRouter(Map); } catch { }
                }
                return _waitingRouter;
            }
        }
        private float _lastDeadlockCheckTime = 0f;
        private double _lastSnapshotPublishSimTime = -999.0;

        private Thread _workerThread;
        private CancellationTokenSource _workerCts;
        private readonly ManualResetEventSlim _pauseEvent = new ManualResetEventSlim(false);
        private readonly object _threadLock = new object();
        private bool _isDisposed = false;

        public IReadOnlyList<SimulatedRobot> Robots => RobotManager.Robots;

        private readonly ConcurrentQueue<Action> _commandQueue = new ConcurrentQueue<Action>();
        private readonly List<string> _eventLogs = new List<string>();
        private readonly List<CollisionEvent> _recentCollisions = new List<CollisionEvent>();
        private readonly SimulationFileLogger _fileLogger = new SimulationFileLogger();

        private readonly object _stateLock = new object();

        public long Tick { get; private set; } = 0;
        public float SimulationTime { get; private set; } = 0f;
        public bool IsRunning { get; private set; } = false;
        public bool IsPaused { get; private set; } = false;

        public event Action<SimulationSnapshot> SnapshotPublished;
        public event Action<string> LogEmitted;
        public event Action<CollisionEvent> CollisionOccurred;
        public event Action<SimulatedRobot, GridPoint> RobotDestinationReached;
        public event Action<int, GridPoint> ManualOverrideExitConfirmed;

        public SimulationSnapshot LatestSnapshot { get; private set; }

        public SimulationEngine(GridMap map, SimulationConfig config = null)
        {
            Config = config ?? new SimulationConfig();
            Map = map ?? throw new ArgumentNullException(nameof(map));
            TaskManager = new TaskManager();
            SortingTaskManager = new SortingTaskManager();
            SortingCoordinator = new SortingCoordinator(SortingTaskManager);
            PathPlanner = new AStarPlanner();
            MultiAgentPathPlanner = new MultiAgentPathPlanner();
            ReservationManager = new GridReservationManager
            {
                DelayReleaseMode = Config.DelayReleaseMode
            };
            CollisionDetector = new CollisionDetector();
            DeadlockManager = new DeadlockManager();

            ReservationManager.LongWaitDetected += OnLongWaitWarning;
            ManualControlService.ManualOverrideExitConfirmed += (id, grid) => ManualOverrideExitConfirmed?.Invoke(id, grid);
        }

        private void OnLongWaitWarning(int robotId, GridPoint grid, float waitTime, string reason)
        {
            Log($"[警告] 机器人 #{robotId} 在 {grid} 等待通行授权已达 {waitTime:F1}s: {reason}");
        }

        public void EnqueueCommand(Action action)
        {
            if (action != null)
            {
                _commandQueue.Enqueue(action);
            }
        }

        public bool QueueManualDriveCommand(int robotId, ManualDriveAction action, bool active)
        {
            // 将人工控制信号排入引擎命令队列，避免 UI 线程直接修改物理状态。
            // robotId：受控机器人编号；action：人工控制动作；active：动作是否处于按下状态。
            lock (_stateLock)
            {
                return ManualControlService.QueueManualDriveCommand(robotId, action, active, this);
            }
        }

        public void AddRobot(SimulatedRobot robot)
        {
            // 向仿真引擎注册并初始化单个机器人实体与关联运动控制器。
            // robot: 待添加的仿真机器人实体。
            lock (_stateLock)
            {
                RobotManager.AddRobot(robot, ReservationManager, TrafficCoordinator);
            }
        }

        public bool RemoveRobot(int robotId)
        {
            // 从仿真引擎注销并安全移除单个机器人。
            // robotId: 待移除的机器人编号。
            lock (_stateLock)
            {
                var robot = RobotManager.GetRobot(robotId);
                if (robot == null) return false;

                CancelNavigation(robotId);
                ReservationManager.UnregisterRobot(robotId);
                TrafficCoordinator.RemoveRobot(robotId);
                RobotManager.RemoveRobot(robotId);
                CollisionDetector.Reset();
                PublishSnapshot();
                return true;
            }
        }

        public MotionController GetMotionController(int robotId)
        {
            // 获取指定机器人关联的底层运动控制器实例。
            // robotId: 目标机器人全局唯一编号。
            return RobotManager.GetMotionController(robotId);
        }

        public SimulatedRobot GetRobot(int robotId)
        {
            // 获取指定机器人实体对象。
            return RobotManager.GetRobot(robotId);
        }

        public bool IsManualExitAwaitingConfirmation(int robotId)
        {
            // 查询指定机器人是否正在等待退出人工控制后的栅格确认。
            // robotId：待查询的机器人编号。
            lock (_stateLock)
            {
                return ManualControlService.IsManualExitAwaitingConfirmation(robotId, RobotManager);
            }
        }

        public long GetRobotPathSessionVersion(int robotId)
        {
            // 获取指定机器人当前自动路径会话版本。
            // robotId：目标机器人编号。
            lock (_stateLock)
            {
                return RobotManager.GetRobotPathSessionVersion(robotId);
            }
        }

        public void SetNavigationConstraint(int robotId, NavigationConstraint constraint) => RobotManager.SetNavigationConstraint(robotId, constraint);

        public NavigationConstraint GetNavigationConstraint(int robotId) => RobotManager.GetNavigationConstraint(robotId);

        public bool IsNavigationGridAllowed(int robotId, GridPoint toGrid)
        {
            // 校验小车是否允许获得指定网格的通行授权，并在所有上货工位执行工位锁物理强阻断。
            var constraint = GetNavigationConstraint(robotId);
            if (constraint != null && constraint.IsForbidden(toGrid)) return false;

            if (StationAuthorizationGuard != null)
            {
                return StationAuthorizationGuard(robotId, toGrid);
            }

            if (Map != null)
            {
                var pickStation = Map.PickStations?.FirstOrDefault(s => s.Position == toGrid);
                if (pickStation != null)
                {
                    // 若全场仅部署 1 台单机且未启用分拣生命周期调度且工位未锁，允许单机直进；
                    // 在多机环境、未部署小车审计测试或工位已被占用锁定时，严格要求持有对应工位锁
                    bool isSingleRobotDirectTest = Robots.Count == 1 &&
                                                   !SortingCoordinator.IsEnabled &&
                                                   !SortingTaskManager.LockManager.IsStationLocked(pickStation.Id);
                    if (!isSingleRobotDirectTest)
                    {
                        if (SortingTaskManager.LockManager.GetHoldingRobotId(pickStation.Id) != robotId)
                        {
                            return false;
                        }
                    }
                }
            }

            return true;
        }

        public void ResetDeadlockCheckTime()
        {
            // 重置死锁检测时钟为当前仿真时间。
            _lastDeadlockCheckTime = SimulationTime;
        }

        public bool IsManualOverrideActive(int robotId)
        {
            // 查询指定机器人是否处于人工接管状态。
            // robotId：待查询的机器人编号。
            lock (_stateLock)
            {
                return ManualControlService.IsManualOverrideActive(robotId, RobotManager);
            }
        }

        public bool EnterManualOverride(int robotId)
        {
            // 取消自动路径并将指定机器人切换为人工接管状态。
            // robotId：要进入人工接管的机器人编号。
            lock (_stateLock)
            {
                return ManualControlService.EnterManualOverride(robotId, this);
            }
        }

        public bool ExitManualOverride(int robotId)
        {
            // 制动指定机器人并恢复其接收后续自动路径的资格。
            // robotId：要退出人工接管的机器人编号。
            lock (_stateLock)
            {
                return ManualControlService.ExitManualOverride(robotId, this);
            }
        }

        public bool LoadRobotPathWithCentering(int robotId, IReadOnlyList<GridPoint> path, int? initialAuthorizedIndex = null, NavigationConstraint constraint = null)
        {
            // 为机器人统一装载导航路径并根据当前物理坐标执行偏位几何中心归正对齐。
            // initialAuthorizedIndex: 可选的初始授权步数索引。
            return NavigationService.LoadRobotPathWithCentering(robotId, path, initialAuthorizedIndex, this, constraint);
        }

        public NavigationResult NavigateRobot(int robotId, GridPoint target, IPathPlanner customPlanner = null)
        {
            // 为指定机器人规划并下发导航路径并自动启动仿真推进。
            // target: 导航目标网格坐标; customPlanner: 可选的定制路径规划器。
            lock (_stateLock)
            {
                return NavigationService.NavigateRobot(robotId, target, customPlanner, this);
            }
        }

        public bool CancelNavigation(int robotId)
        {
            // 取消指定机器人的当前导航路径并下发制动信号。
            lock (_stateLock)
            {
                return NavigationService.CancelNavigation(robotId, this);
            }
        }

        public MultiAgentPlanResult PlanMultiAgentPaths(IReadOnlyList<AgentTask> tasks, MultiAgentPlanOptions options = null)
        {
            // 为多机器人机群规划无时空冲突的协同路径。
            // tasks: 各智能体起终点任务列表; options: 可选的多机规划参数。
            lock (_stateLock)
            {
                return NavigationService.PlanMultiAgentPaths(tasks, options, this);
            }
        }

        public void SetRobots(IEnumerable<SimulatedRobot> robots)
        {
            // 重新批量部署并配置仿真机群。
            // robots: 待注入的仿真机器人集合。
            lock (_stateLock)
            {
                IsNavigationPaused = false;
                RobotManager.SetRobots(robots, ReservationManager, TrafficCoordinator);
                CollisionDetector.Reset();
                _recentCollisions.Clear();
                PublishSnapshot();
            }
        }

        public void Start()
        {
            // 启动仿真时钟并开始物理时序推进。
            lock (_stateLock)
            {
                IsRunning = true;
                IsPaused = false;
                if (Config.EnableBackgroundWorker)
                {
                    EnsureWorkerThreadStarted();
                    _pauseEvent.Set();
                }
                Log("仿真引擎已启动");
                PublishSnapshot();
            }
        }

        public void Pause()
        {
            // 暂停物理仿真时序推进并保持当前状态不变。
            lock (_stateLock)
            {
                IsPaused = true;
                _pauseEvent.Reset();
                Log("仿真引擎已暂停");
                PublishSnapshot();
            }
        }

        public void Resume()
        {
            // 恢复物理仿真时序的连续运行。
            lock (_stateLock)
            {
                if (!IsRunning)
                {
                    IsRunning = true;
                }
                IsPaused = false;
                if (Config.EnableBackgroundWorker)
                {
                    EnsureWorkerThreadStarted();
                    _pauseEvent.Set();
                }
                Log("仿真引擎已恢复运行");
                PublishSnapshot();
            }
        }

        public bool IsNavigationPaused { get; private set; }
        public string SpeedLimitReason { get; private set; } = string.Empty;

        public void PauseNavigation()
        {
            // 暂停导航任务中所有机器人的运动：下发 0 距离或 0 角度制动信号 (以最大减速度减速)，不清除任何路径或预约资源。
            lock (_stateLock)
            {
                IsNavigationPaused = true;
                foreach (var robot in Robots)
                {
                    if (RobotManager.ManualOverrideRobotIds.Contains(robot.Id)) continue;
                    var stopCmd = (robot.MotionState is RobotMotionState.TurningLeft or RobotMotionState.TurningRight)
                        ? RobotCommand.Rotate(0f)
                        : RobotCommand.Move(0f);
                    robot.ExecuteCommand(stopCmd);
                }
                if (!IsRunning)
                {
                    Start();
                }
                else if (IsPaused)
                {
                    Resume();
                }
                PublishSnapshot();
            }
        }

        public void ResumeNavigation()
        {
            // 恢复所有机器人按原规划路径继续行进。
            lock (_stateLock)
            {
                IsNavigationPaused = false;
                if (!IsRunning)
                {
                    Start();
                }
                else if (IsPaused)
                {
                    Resume();
                }
                PublishSnapshot();
            }
        }

        public void Reset(GridMap newMap = null)
        {
            // 将整个仿真引擎状态、时间、日志与机群重置复位。
            // newMap: 可选的新地图模型。
            StopWorkerThread();
            _pauseEvent.Reset();
            lock (_stateLock)
            {
                IsRunning = false;
                IsPaused = false;
                IsNavigationPaused = false;
                Tick = 0;
                SimulationTime = 0f;
                _eventLogs.Clear();
                _recentCollisions.Clear();
                ReservationManager.Clear();
                CollisionDetector.Reset();
                DeadlockManager.Reset();
                LatestDeadlockReport = null;
                _lastDeadlockCheckTime = 0f;
                TrafficCoordinator.Clear();
                TaskManager.Clear();
                RobotManager.Clear();

                if (newMap != null)
                {
                    Map = newMap;
                }

                Log("仿真引擎已重置");
                PublishSnapshot();
            }
        }

        private void EnsureWorkerThreadStarted()
        {
            // 确保后台独立高精度物理仿真工作线程已创建并启动。
            lock (_threadLock)
            {
                if (_isDisposed) return;
                if (_workerThread != null && _workerThread.IsAlive) return;

                _workerCts = new CancellationTokenSource();
                _workerThread = new Thread(() => WorkerLoop(_workerCts.Token))
                {
                    Name = "SimulationEngine_WorkerLoop",
                    IsBackground = true,
                    Priority = ThreadPriority.AboveNormal
                };
                _workerThread.Start();
            }
        }

        private void StopWorkerThread()
        {
            // 安全停止并等待后台物理仿真工作线程优雅退出。
            lock (_threadLock)
            {
                if (_workerThread == null) return;

                try
                {
                    _workerCts?.Cancel();
                    _pauseEvent.Set();
                    if (_workerThread.IsAlive)
                    {
                        _workerThread.Join(500);
                    }
                }
                catch
                {
                    // 忽略退出异常
                }
                finally
                {
                    _workerCts?.Dispose();
                    _workerCts = null;
                    _workerThread = null;
                }
            }
        }

        private void WorkerLoop(CancellationToken ct)
        {
            // 后台工作线程主循环函数，严格按固定时钟周期独立推进物理步进。
            // ct: 线程取消通知令牌。
            var sw = Stopwatch.StartNew();

            while (!ct.IsCancellationRequested)
            {
                try
                {
                    float fixedDt = Config.FixedDeltaTime;
                    float effectiveMultiplier = CalculateEffectiveSpeedMultiplier();
                    double targetIntervalSeconds = fixedDt > 0f ? fixedDt / effectiveMultiplier : 0.1;

                    // 若处于未启动或暂停状态，安全挂起等待唤醒信号
                    if (!IsRunning || IsPaused)
                    {
                        _pauseEvent.Wait(ct);
                        sw.Restart();
                        continue;
                    }

                    double startTime = sw.Elapsed.TotalSeconds;

                    lock (_stateLock)
                    {
                        if (IsRunning && !IsPaused)
                        {
                            ProcessPendingCommands();
                            ExecuteTick(forceSingleStep: false);
                        }
                    }

                    double elapsed = sw.Elapsed.TotalSeconds - startTime;
                    double sleepSeconds = targetIntervalSeconds - elapsed;

                    if (sleepSeconds > 0.001)
                    {
                        int sleepMs = (int)(sleepSeconds * 1000);
                        if (sleepMs > 0)
                        {
                            Thread.Sleep(sleepMs);
                        }
                    }
                }
                catch (OperationCanceledException)
                {
                    break;
                }
                catch (Exception ex)
                {
                    Log($"[引擎后台循环异常] {ex.Message}");
                    Thread.Sleep(50);
                }
            }
        }

        private float CalculateEffectiveSpeedMultiplier()
        {
            // 根据规划队列和死锁状态计算安全的实际物理快进倍率。
            float requested = Config.RequestedSpeedMultiplier;
            if (requested != 1f && requested != 2f && requested != 5f) requested = 1f;

            float effective = requested;
            string reason = string.Empty;
            if (LatestDeadlockReport?.IsDeadlockActive == true)
            {
                effective = 1f;
                reason = "死锁恢复中";
            }
            else if (RcsPlanningDispatcher.Default.PendingQueueCount > 0)
            {
                effective = Math.Min(effective, 2f);
                if (effective < requested) reason = "规划队列处理中";
            }

            Config.EffectiveSpeedMultiplier = effective;
            SpeedLimitReason = reason;
            return effective;
        }

        public void Dispose()
        {
            // 释放引擎持有的后台线程与同步信号量资源。
            if (_isDisposed) return;
            _isDisposed = true;
            StopWorkerThread();
            _pauseEvent.Dispose();
            _fileLogger.Dispose();
        }

        public void ProcessPendingCommands()
        {
            while (_commandQueue.TryDequeue(out var cmd))
            {
                cmd?.Invoke();
            }
        }

        public SimulationSnapshot StepSingleTick()
        {
            lock (_stateLock)
            {
                ProcessPendingCommands();
                return ExecuteTick(forceSingleStep: true);
            }
        }

        public SimulationSnapshot Step()
        {
            lock (_stateLock)
            {
                ProcessPendingCommands();

                if (!IsRunning || IsPaused)
                {
                    return LatestSnapshot ?? BuildSnapshot();
                }
                return ExecuteTick(forceSingleStep: false);
            }
        }

        private SimulationSnapshot ExecuteTick(bool forceSingleStep)
        {
            // 步骤 1：处理外部排队命令 (已在入口调用 ProcessPendingCommands 统一处理)

            float dt = Config.FixedDeltaTime;
            float cellSize = Map.CellSizeMeters;

            // 步骤 2：读取一致的当前状态 & 更新任务分配
            TaskManager.AssignPendingTasks(Robots, Map, PathPlanner, (robot, task, path) =>
            {
                LoadRobotPathWithCentering(robot.Id, path);
                Log($"任务 #{task.Id} 分配给机器人 #{robot.Id}，前往上货点 {task.PickStation.Name}");
            });

            // 步骤 3：更新在途任务状态 (模拟上货/卸货计时)
            TaskManager.UpdateActiveTasks(dt, Robots, Map, PathPlanner,
                onProceedToDrop: (robot, task, path) =>
                {
                    LoadRobotPathWithCentering(robot.Id, path);
                    Log($"机器人 #{robot.Id} 完成上货，装载货物前往卸货点 {task.DropStation.Name}");
                },
                onTaskCompleted: (robot, task) =>
                {
                    robot.Controller.ClearPath();
                    ReservationManager.ReleaseRobotReservations(robot.Id, robot.ConfirmedGrid);
                    Log($"机器人 #{robot.Id} 完成卸货，任务 #{task.Id} 已顺利完成！");
                });

            // 步骤 4：处理交通预约授权
            if (!IsNavigationPaused)
            {
                TrafficCoordinator.UpdateLookaheadAuthorizations(Robots, RobotManager.MotionControllers, ReservationManager, Config, RobotManager.ManualOverrideRobotIds, dt, SimulationTime, Log, (robotId, toGrid) => IsNavigationGridAllowed(robotId, toGrid));

                // 步骤 4.1：回收长期未取得确认栅格进展的远端预约，避免陈旧预约永久堵塞通道。
                TrafficCoordinator.MaintainReservationProgressWatchdog(Robots, RobotManager.MotionControllers, ReservationManager, Config, RobotManager.ManualOverrideRobotIds, RobotManager.ManualExitAwaitingConfirmationRobotIds, SimulationTime, Log);

                // 步骤 4.2：周期性死锁拓扑诊断与在线协同重规划自主消解 (后台线程环境自适应降频为 0.5 秒以灵敏响应，单步测试环境自适应 0.2 秒)
                float deadlockInterval = Config.DeadlockCheckIntervalSeconds ?? (Config.EnableBackgroundWorker ? 0.5f : 0.2f);
                if (Robots.Count > 1 && (SimulationTime - _lastDeadlockCheckTime >= deadlockInterval || _lastDeadlockCheckTime <= 0f))
                {
                    _lastDeadlockCheckTime = SimulationTime;
                    LatestDeadlockReport = DeadlockManager.Diagnose(Robots, ReservationManager, Map, SimulationTime, id => GetMotionController(id));
                    if (Config.AutoReplanningOnDeadlock && DeadlockResolver != null)
                    {
                        DeadlockResolver.TryResolve(LatestDeadlockReport, this);
                    }
                }
            }

            // 步骤 5：生成机器人基础指令 (仅在拥有活动导航路径时由控制器下发指令，否则保留外部直接下发的手动控制信号)
            if (SortingCoordinator.IsEnabled)
            {
                if (SortingCoordinator.AutoGenerateTasksEnabled)
                {
                    SortingCoordinator.EnsurePendingTasks(this, Math.Max(5, Robots.Count));
                }
                SortingCoordinator.Tick(dt, SimulationTime, Robots);
                SortingCoordinator.UpdateWaitingQueue(this);
                SortingCoordinator.DispatchQueueHead(this);
            }
            foreach (var robot in Robots)
            {
                if (RobotManager.ManualOverrideRobotIds.Contains(robot.Id)) continue;
                if (robot.Controller.HasPath && !robot.Controller.IsPathCompleted)
                {
                    if (IsNavigationPaused)
                    {
                        var stopCmd = (robot.MotionState is RobotMotionState.TurningLeft or RobotMotionState.TurningRight)
                            ? RobotCommand.Rotate(0f)
                            : RobotCommand.Move(0f);
                        robot.ExecuteCommand(stopCmd);
                    }
                    else
                    {
                        var cmd = robot.ComputeNextMotionCommand(cellSize, dt);
                        robot.ExecuteCommand(cmd);
                    }
                }
            }

            // 步骤 6：推进机器人运动动力学步进
            foreach (var robot in Robots)
            {
                robot.Step(dt, cellSize);
            }

            if (IsNavigationPaused && Config.EnableBackgroundWorker && Robots.All(r => r.LinearVelocity <= 0.001f && Math.Abs(r.AngularVelocity) <= 0.01f))
            {
                if (!IsPaused && IsRunning)
                {
                    Pause();
                }
            }

            // 步骤 7：独立碰撞检测与局部急停隔离 (保持引擎调度简洁明了)
            var newCollisions = CollisionDetector.UpdateCollisions(SimulationTime, Robots, Map);
            foreach (var col in newCollisions)
            {
                _recentCollisions.Add(col);
                Log(col.ToString());
                CollisionOccurred?.Invoke(col);

                StopInvolvedRobot(col.RobotId1);
                if (col.RobotId2.HasValue)
                {
                    StopInvolvedRobot(col.RobotId2.Value);
                }
            }

            // 步骤 8：更新任务与资源占用 (基于地标确认执行双格安全锁交接与释放)
            foreach (var robot in Robots)
            {
                if (ManualControlService.HandleManualRobotTick(robot, this))
                {
                    continue;
                }
                var controller = robot.Controller;
                if (controller != null)
                {
                    if (controller.HasPath && controller.CurrentTargetIndex < controller.CurrentPath.Count)
                    {
                        GridPoint lastConfirmed = controller.LastConfirmedGrid;
                        GridPoint targetGrid = controller.CurrentPath[controller.CurrentTargetIndex];

                        ReservationManager.UpdateOccupancyAndRelease(
                            robot.Id,
                            lastConfirmed,
                            targetGrid,
                            robot.ConfirmedGrid);

                        ReservationManager.SweepHistoricalReservations(
                            robot.Id,
                            controller.CurrentPath,
                            robot.ConfirmedGrid);

                        if (robot.ConfirmedGrid == targetGrid)
                        {
                            controller.AdvanceConfirmedGrid(targetGrid);
                        }

                        // 核心：若小车位于卸货工位 (DropStations)，严禁提前释放身后的门禁通道栅格，必须保留作为出门通道！
                        bool isAtDropStation = Map?.DropStations != null && Map.DropStations.Any(s => s.Position == robot.ConfirmedGrid);

                        // 转向脱离提前释放：小车在拐角点完成转向且停稳后，车体已退出身后网格，提前释放身后的 G_{i-1} 及其边锁以提升通道吞吐率 (卸货工位除外)
                        if (!isAtDropStation && controller.ConsumeTurnCompleted())
                        {
                            ReservationManager.ReleasePreviousGridOnTurnCompleted(robot.Id, robot.ConfirmedGrid);
                        }

                        // 排队停稳即刻释放：在等待区或到达即释放模式下，在途小车在当前确认网格完全停稳时，车体已完全收容在网格内，立即释放身后历史栅格与通道边锁 (卸货工位除外)
                        if (!isAtDropStation &&
                            robot.MotionState == RobotMotionState.Stopped &&
                            robot.LinearVelocity <= robot.Config.SpeedTolerance &&
                            Math.Abs(robot.AngularVelocity) <= 0.05f &&
                            (ReservationManager.DelayReleaseMode == ThreeGridDelayReleaseMode.ReleaseAllExceptDestinationOnArrival ||
                             (Map?.WaitingStations != null && Map.WaitingStations.Any(s => s.Position == robot.ConfirmedGrid))))
                        {
                            ReservationManager.ReleasePreviousGridsOnQueueStopped(robot.Id, robot.ConfirmedGrid);
                        }
                    }

                    // 检查机器人是否到达终点停稳
                    if (controller.HasPath && controller.IsPathCompleted && robot.MotionState == RobotMotionState.Stopped)
                    {
                        bool isAtDropStation = Map?.DropStations != null && Map.DropStations.Any(s => s.Position == robot.ConfirmedGrid);
                        ReservationManager.DelayReleaseMode = isAtDropStation
                            ? ThreeGridDelayReleaseMode.RetainPreviousGridOnDestination
                            : Config.DelayReleaseMode;
                        ReservationManager.OnDestinationReached(robot.Id, robot.ConfirmedGrid, isAtDropStation);

                        RobotDestinationReached?.Invoke(robot, robot.ConfirmedGrid);
                        TaskManager.HandleDestinationArrival(robot, controller, Log);
                    }
                }
            }

            // 步骤 9：更新仿真时间并按需发布权威快照 (后台工作线程按 ~40Hz 节流发布以极大削减短命堆对象 GC 开销，单步及碰撞时全量发布)
            SimulationTime += dt;
            Tick++;

            bool shouldPublish = forceSingleStep ||
                                 LatestSnapshot == null ||
                                 newCollisions.Count > 0 ||
                                 (SimulationTime - _lastSnapshotPublishSimTime) >= 0.025f;

            if (shouldPublish)
            {
                _lastSnapshotPublishSimTime = SimulationTime;
                return PublishSnapshot();
            }

            return LatestSnapshot;
        }

        public SimulationSnapshot PublishSnapshot()
        {
            var snapshot = BuildSnapshot();
            LatestSnapshot = snapshot;
            SnapshotPublished?.Invoke(snapshot);
            return snapshot;
        }

        public SimulationSnapshot BuildSnapshot()
        {
            // 构建并生成不可变的权威状态快照。
            return SimulationSnapshotBuilder.Build(this, _recentCollisions, _eventLogs);
        }

        public bool TryResolveDeadlockByGlobalReplanning()
        {
            // 当局部死锁脱困无解时启动后台异步任务执行全图机群时空协同重规划 (Tier 3 保底自愈)。
            return DeadlockResolver != null && DeadlockResolver.TryResolveByGlobalReplanning(this);
        }

        public HashSet<GridPoint> GetImpassableGrids(int? excludeRobotId = null)
        {
            // 提取全图所有已碰撞急停、到站停靠或故障失能机器人的物理包络侵占网格集合。
            // excludeRobotId: 需排除的自身机器人编号。
            return DeadlockResolver != null ? DeadlockResolver.GetImpassableGrids(this, excludeRobotId) : new HashSet<GridPoint>();
        }

        public HashSet<GridPoint> GetDynamicObstaclesForReplanning(int replanningRobotId, IEnumerable<int> coReplanningRobotIds = null)
        {
            // 提取重规划时必须绝对绕开的动态硬障碍物网格集合 (含停泊车、死锁/低速车及其占有栅格)。
            // replanningRobotId: 当前执行重规划的机器人全局编号; coReplanningRobotIds: 同时参与时空协同重规划的一组机器人编号集合。
            return DeadlockResolver != null ? DeadlockResolver.GetDynamicObstaclesForReplanning(this, replanningRobotId, coReplanningRobotIds) : new HashSet<GridPoint>();
        }

        private void StopInvolvedRobot(int robotId)
        {
            // 对发生碰撞的涉事机器人执行局部安全急停并释放前方未通行预约，保留终点目标自愈重走。
            NavigationService.HandleCollisionStopAndRecovery(robotId, this);
        }

        public void ResetCollisionStats()
        {
            // 重置碰撞检测器、清空碰撞历史记录并将所有小车的碰撞状态置零。
            lock (_stateLock)
            {
                CollisionDetector.Reset();
                _recentCollisions.Clear();
                foreach (var r in Robots)
                {
                    r.HasCollided = false;
                }
                PublishSnapshot();
            }
        }

        public void Log(string message)
        {
            string entry = $"[{SimulationTime:F1}s] {message}";
            _eventLogs.Add(entry);
            _fileLogger.Append(entry);
            LogEmitted?.Invoke(entry);
        }
    }
}
