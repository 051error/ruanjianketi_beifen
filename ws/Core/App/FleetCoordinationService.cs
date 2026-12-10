using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Traffic;
using WarehouseGridSimulation.Core.Tasks;

namespace WarehouseGridSimulation.Core.App
{
    /// <summary>
    /// 机群多机协同调度编排服务 (FleetCoordinationService)。
    /// 统一负责多机时空路径规划启动、后台异步接力规划、退出人工控制后的异步恢复寻路及安全排队注入。
    /// </summary>
    public class FleetCoordinationService
    {
        public MultiAgentPlanResult StartMultiRobotNavigation(
            IReadOnlyList<GridPoint> targets,
            IMultiAgentPathPlanner planner,
            MultiAgentPlanOptions options,
            SimulationEngine engine,
            GridMap currentMap)
        {
            // 为当前机群规划并装载协同路径后启动仿真。
            // targets: 与当前机器人稳定顺序对应的目标栅格; planner: 多智能体规划器; options: 规划参数; engine: 当前仿真引擎实例; currentMap: 当前网格地图模型。
            if (engine == null || targets == null || targets.Count == 0) return MultiAgentPlanResult.Fail("请先生成机群与目标点！");
            var robots = engine.Robots;
            if (robots.Count == 0) return MultiAgentPlanResult.Fail("请先生成机群与目标点！");
            if (robots.Any(robot => engine.IsManualOverrideActive(robot.Id) || engine.IsManualExitAwaitingConfirmation(robot.Id)))
            {
                return MultiAgentPlanResult.Fail("存在人工控制中或等待栅格确认的机器人，请先完成退出手动控制后再执行多机协同规划。");
            }
            var selectedPlanner = planner ?? engine.MultiAgentPathPlanner ?? MultiAgentPlannerRegistry.Default;
            var planOptions = options ?? new MultiAgentPlanOptions();
            var tasks = new List<AgentTask>();
            for (int index = 0; index < robots.Count && index < targets.Count; index++) tasks.Add(new AgentTask(robots[index].Id, robots[index].ConfirmedGrid, targets[index]));
            var result = selectedPlanner.Plan(currentMap, tasks, planOptions);
            if (!result.Success || result.IsTimeout) return result;
            for (int index = 0; index < robots.Count && index < result.AgentPaths.Count; index++) engine.LoadRobotPathWithCentering(robots[index].Id, result.AgentPaths[index], 0);
            engine.Start();
            return result;
        }

        public void StopMultiRobotNavigation(SimulationEngine engine)
        {
            // 暂停当前多机导航的物理推进。
            engine?.Pause();
        }

        public bool QueueRobotPath(
            int robotId,
            IReadOnlyList<GridPoint> path,
            long expectedGeneration,
            long expectedPathSessionVersion,
            SimulationEngine engine,
            long currentEngineGeneration,
            Action<bool> onApplied = null,
            NavigationConstraint constraint = null)
        {
            // 将新路径安全排入指定引擎会话和路径版本的命令队列。
            // robotId: 目标机器人编号; path: 待装载路径; expectedGeneration: 发起规划时捕获的引擎代次; expectedPathSessionVersion: 发起规划时捕获的路径会话版本; currentEngineGeneration: 当前引擎代次; onApplied: 路径装载完成的回调。
            var capturedEngine = engine;
            if (capturedEngine == null || expectedGeneration != currentEngineGeneration || path == null || path.Count == 0)
            {
                onApplied?.Invoke(false);
                return false;
            }
            capturedEngine.EnqueueCommand(() =>
            {
                if (capturedEngine != engine || expectedGeneration != currentEngineGeneration || capturedEngine.GetRobot(robotId) == null)
                {
                    onApplied?.Invoke(false);
                    return;
                }
                if (capturedEngine.IsManualOverrideActive(robotId) || capturedEngine.GetRobotPathSessionVersion(robotId) != expectedPathSessionVersion)
                {
                    onApplied?.Invoke(false);
                    return;
                }

                var robot = capturedEngine.GetRobot(robotId);
                // 时效性核验 1：规划起点必须与小车最新确认网格一致
                if (robot.ConfirmedGrid != path[0])
                {
                    onApplied?.Invoke(false);
                    return;
                }

                // The traffic coordinator safely queues movement behind occupied first steps; only collided obstacles reject loading.
                if (path.Count > 1)
                {
                    var nextStep = path[1];
                    if (capturedEngine.ReservationManager.OccupiedGrids.TryGetValue(nextStep, out int occ) && occ != robotId && capturedEngine.GetRobot(occ)?.HasCollided == true)
                    {
                        onApplied?.Invoke(false);
                        return;
                    }
                }

                bool loaded = capturedEngine.LoadRobotPathWithCentering(robotId, path, 0, constraint);
                onApplied?.Invoke(loaded);
            });
            return true;
        }

        public bool StartMultiRobotNavigationForRobot(
            int robotId,
            GridPoint target,
            IMultiAgentPathPlanner planner,
            long expectedGeneration,
            SimulationEngine engine,
            long currentEngineGeneration,
            GridMap currentMap,
            Action<RobotPathPlanningCompletedEvent> onCompleted,
            NavigationConstraint constraint = null,
            Action onPlanningStarted = null,
            NavigationIntent intent = NavigationIntent.Normal,
            long requestId = 0)
        {
            // 在后台规划指定机器人的无尽模式后续航段。
            // target: 下一个目标栅格; onCompleted: 异步规划完成回调; customBlocked: 可选的自定义动态障碍或单向通道禁行过滤器。
            var capturedEngine = engine;
            if (capturedEngine == null || expectedGeneration != currentEngineGeneration) return false;
            var robot = capturedEngine.GetRobot(robotId);
            if (robot == null) return false;
            long pathSessionVersion = capturedEngine.GetRobotPathSessionVersion(robotId);
            var startGrid = robot.ConfirmedGrid;
            var dynamicObstacles = GetNonCooperativeObstacleGrids(capturedEngine, robotId);
            var map = currentMap;
            RcsPlanningDispatcher.Default.EnqueuePlanningTask(
                work: () =>
                {
                    onPlanningStarted?.Invoke();
                    int? preferredParityY = null;
                    int? preferredParityX = null;

                    int[] rowLoads = null;
                    int[] colLoads = null;
                    if (map != null && capturedEngine?.Robots != null)
                    {
                        rowLoads = new int[map.Height];
                        colLoads = new int[map.Width];
                        foreach (var otherRobot in capturedEngine.Robots)
                        {
                            if (otherRobot.Id != robotId)
                            {
                                var pt = otherRobot.ConfirmedGrid;
                                if (pt.Y >= 0 && pt.Y < map.Height) rowLoads[pt.Y]++;
                                if (pt.X >= 0 && pt.X < map.Width) colLoads[pt.X]++;
                            }
                        }
                    }

                    var result = (planner ?? MultiAgentPlannerRegistry.Default).Plan(map, new List<AgentTask> { new AgentTask(robotId, startGrid, target) }, new MultiAgentPlanOptions
                    {
                        TimeoutMilliseconds = 2000,
                        WhcaWindowK = 18,
                        EcbsSuboptimality = 1.30,
                        ApplyRackProximityPenalty = false,
                        EnableDirectionalParityFlow = true,
                        PreferredParityY = preferredParityY,
                        PreferredParityX = preferredParityX,
                        LaneRowCongestionLoads = rowLoads,
                        LaneColCongestionLoads = colLoads,
                        IsDynamicBlocked = point =>
                        {
                            if (point == target) return false;
                            if (dynamicObstacles.Contains(point)) return true;
                            return constraint != null && constraint.IsForbidden(point);
                        }
                    });
                    if (result.Success && result.AgentPaths?.Count > 0)
                    {
                        QueueRobotPath(robotId, result.AgentPaths[0], expectedGeneration, pathSessionVersion, capturedEngine, currentEngineGeneration, loaded => onCompleted?.Invoke(new RobotPathPlanningCompletedEvent(expectedGeneration, robotId, target, loaded, intent, requestId, loaded ? SortingNavigationFailureKind.None : SortingNavigationFailureKind.PathLoadRejected, loaded ? null : "Path load rejected.")), constraint);
                    }
                    else
                    {
                        onCompleted?.Invoke(new RobotPathPlanningCompletedEvent(expectedGeneration, robotId, target, false, intent, requestId, result.IsTimeout ? SortingNavigationFailureKind.PlannerTimedOut : SortingNavigationFailureKind.PlannerFailed, result.Message));
                    }
                },
                onExpired: () =>
                {
                    onCompleted?.Invoke(new RobotPathPlanningCompletedEvent(expectedGeneration, robotId, target, false, intent, requestId, SortingNavigationFailureKind.QueueExpired, "Planning queue expired."));
                },
                maxQueueWaitMilliseconds: 10000.0,
                priority: intent == NavigationIntent.MoveToDrop ? PlanningWorkPriority.High : PlanningWorkPriority.Normal);
            return true;
        }

        private static HashSet<GridPoint> GetNonCooperativeObstacleGrids(SimulationEngine engine, int replanningRobotId)
        {
            // Returns only robots that cannot cooperate with normal traffic as permanent planning obstacles.
            // engine: Current simulation engine; replanningRobotId: Robot whose route is being planned.
            var blocked = new HashSet<GridPoint>();
            foreach (var robot in engine.Robots)
            {
                if (robot.Id == replanningRobotId) continue;
                if (robot.HasCollided || engine.IsManualOverrideActive(robot.Id) || engine.IsManualExitAwaitingConfirmation(robot.Id))
                {
                    blocked.Add(robot.ConfirmedGrid);
                }
            }
            return blocked;
        }

        public bool RequestRecoveryPathToTarget(
            int robotId,
            GridPoint target,
            IMultiAgentPathPlanner planner,
            long expectedGeneration,
            SimulationEngine engine,
            long currentEngineGeneration,
            GridMap currentMap,
            Action<RobotRecoveryPlanningCompletedEvent> onCompleted,
            Action onPlanningStarted = null)
        {
            // 为完成手动退出确认的单台小车异步恢复至原目标路径。
            var capturedEngine = engine;
            if (capturedEngine == null || expectedGeneration != currentEngineGeneration) return false;
            if (capturedEngine.IsManualOverrideActive(robotId) || capturedEngine.IsManualExitAwaitingConfirmation(robotId)) return false;
            var robot = capturedEngine.GetRobot(robotId);
            if (robot == null) return false;
            long pathSessionVersion = capturedEngine.GetRobotPathSessionVersion(robotId);
            var startGrid = robot.ConfirmedGrid;
            var dynamicObstacles = GetNonCooperativeObstacleGrids(capturedEngine, robotId);
            var map = currentMap;
            RcsPlanningDispatcher.Default.EnqueuePlanningTask(
                work: () =>
                {
                    onPlanningStarted?.Invoke();
                    var result = (planner ?? MultiAgentPlannerRegistry.Default).Plan(map, new List<AgentTask> { new AgentTask(robotId, startGrid, target) }, new MultiAgentPlanOptions
                    {
                        TimeoutMilliseconds = 1500,
                        WhcaWindowK = 18,
                        EcbsSuboptimality = 1.30,
                        IsDynamicBlocked = point => dynamicObstacles.Contains(point)
                    });
                    if (result.Success && result.AgentPaths?.Count > 0)
                    {
                        QueueRobotPath(robotId, result.AgentPaths[0], expectedGeneration, pathSessionVersion, capturedEngine, currentEngineGeneration, loaded => onCompleted?.Invoke(new RobotRecoveryPlanningCompletedEvent(expectedGeneration, robotId, target, loaded)));
                    }
                    else
                    {
                        onCompleted?.Invoke(new RobotRecoveryPlanningCompletedEvent(expectedGeneration, robotId, target, false));
                    }
                },
                onExpired: () =>
                {
                    onCompleted?.Invoke(new RobotRecoveryPlanningCompletedEvent(expectedGeneration, robotId, target, false));
                },
                maxQueueWaitMilliseconds: 10000.0,
                priority: PlanningWorkPriority.Critical);
            return true;
        }

        public MultiAgentPlanResult PlanMultiAgentPaths(
            IReadOnlyList<AgentTask> tasks,
            MultiAgentPlanOptions options,
            SimulationEngine engine)
        {
            // 为调用方提供多智能体路径规划结果而不修改当前机器人路径。
            // tasks: 待规划的智能体任务。
            return engine == null ? MultiAgentPlanResult.Fail("仿真引擎未就绪") : engine.PlanMultiAgentPaths(tasks, options);
        }
    }
}
