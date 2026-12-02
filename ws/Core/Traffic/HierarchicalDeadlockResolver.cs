using System;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Robots;

namespace WarehouseGridSimulation.Core.Traffic
{
    /// <summary>
    /// 分级死锁自愈解算器默认实现。
    /// 包含外围单车极速切环 (Tier 1)、局部时空协同重规划 (Tier 2)、全局全量重规划 (Tier 3) 及长等待/停泊车避障。
    /// </summary>
    public class HierarchicalDeadlockResolver : IDeadlockResolver
    {
        private volatile bool _isGlobalReplanningActive = false;
        private float _lastGlobalReplanTime = -999f;
        private float _lastLocalCongestionReplanTime = -999f;
        private long _cachedObstaclesTick = -1;
        private readonly Dictionary<int, List<GridPoint>> _cachedLowSpeedEnvelopes = new Dictionary<int, List<GridPoint>>();

        public bool TryResolve(DeadlockDiagnosticReport report, SimulationEngine engine)
        {
            // 根据死锁诊断报告状态分发执行对应的消解策略。
            // report: 死锁诊断分析报告; engine: 当前仿真引擎实例。
            if (report == null || engine == null) return false;

            return report.Status switch
            {
                DeadlockStatus.NeedGlobalReplanning => TryResolveDeadlockByReplanning(report, engine),
                DeadlockStatus.StationaryBlockage => TryResolveStationaryBlockageByReplanning(report, engine),
                DeadlockStatus.CongestionCluster => TryResolveCongestionClusterByReplanning(report, engine),
                DeadlockStatus.CascadingLongWaitBlockage => TryResolveLongWaitBlockageByReplanning(report, engine),
                _ => false
            };
        }

        public bool TryResolveDeadlockByReplanning(DeadlockDiagnosticReport report, SimulationEngine engine)
        {
            // 检测到死锁环时优先调度外围单车破环避让，失败时后备执行多智能体时空协同重规划。
            if (report?.DeadlockCycles == null || report.DeadlockCycles.Count == 0 || engine.MultiAgentPathPlanner == null)
            {
                return false;
            }

            // -------------------------------------------------------------
            // 第一级脱困策略：外围单车极速切环 (Victim Selection，耗时 < 1ms)
            // -------------------------------------------------------------
            foreach (var cycle in report.DeadlockCycles)
            {
                int victimId = cycle.BestVictimAgentId;
                if (victimId > 0 && engine.PathPlanner != null)
                {
                    var victimRobot = engine.GetRobot(victimId);
                    var victimMc = engine.GetMotionController(victimId);
                    if (victimRobot != null && victimMc != null && victimMc.HasPath && victimMc.CurrentPath.Count > 0)
                    {
                        var target = victimMc.CurrentPath[^1];

                        var blockedByOthers = new HashSet<GridPoint>(GetImpassableGrids(engine, victimId));
                        foreach (int otherId in cycle.Agents)
                        {
                            if (otherId != victimId)
                            {
                                var otherRobot = engine.GetRobot(otherId);
                                if (otherRobot != null) blockedByOthers.Add(otherRobot.ConfirmedGrid);
                            }
                        }

                        var singleResult = engine.PathPlanner.PlanPath(engine.Map, victimRobot.ConfirmedGrid, target, pt => pt != target && blockedByOthers.Contains(pt));
                        if (singleResult.Success && singleResult.Path != null && singleResult.Path.Count > 0)
                        {
                            engine.LoadRobotPathWithCentering(victimId, singleResult.Path, 0);

                            engine.DeadlockManager.Reset();
                            engine.ResetDeadlockCheckTime();
                            engine.Log($"[外围单车破环成功] 成功调度外围边缘小车 #{victimId} 侧向避让，死锁环瞬间打破，机群全线自发疏通！");
                            return true;
                        }
                    }
                }
            }

            // -------------------------------------------------------------
            // 第二级脱困策略：后备局部多智能体时空协同重规划 (ECBS/WHCA*)
            // -------------------------------------------------------------
            var involvedRobotIds = new HashSet<int>();
            foreach (var cycle in report.DeadlockCycles)
            {
                foreach (int rId in cycle.Agents)
                {
                    involvedRobotIds.Add(rId);
                }
            }

            var replanTasks = new List<AgentTask>();
            var replanRobots = new List<SimulatedRobot>();
            foreach (int rId in involvedRobotIds)
            {
                var r = engine.GetRobot(rId);
                var mc = engine.GetMotionController(rId);
                if (r != null && mc != null && mc.HasPath && mc.CurrentPath.Count > 0)
                {
                    var target = mc.CurrentPath[^1];
                    replanTasks.Add(new AgentTask(r.Id, r.ConfirmedGrid, target));
                    replanRobots.Add(r);
                }
            }

            if (replanTasks.Count < 2)
            {
                if (engine.Config.EnableGlobalReplanningOnDeadlock)
                {
                    return TryResolveByGlobalReplanning(engine);
                }
                return false;
            }

            engine.Log($"[死锁诊断] {report.ResolutionDetails}，正在启动在线协同重规划...");
            var dynamicObstaclesForMa = GetDynamicObstaclesForReplanning(engine, -1, replanTasks.Select(t => t.AgentId));
            var replanResult = engine.MultiAgentPathPlanner.Plan(engine.Map, replanTasks, new MultiAgentPlanOptions
            {
                TimeoutMilliseconds = 1500,
                WhcaWindowK = 18,
                EcbsSuboptimality = 1.30,
                IsDynamicBlocked = pt => dynamicObstaclesForMa.Contains(pt)
            });

            if (replanResult.Success && replanResult.AgentPaths != null && replanResult.AgentPaths.Count == replanRobots.Count)
            {
                for (int i = 0; i < replanRobots.Count; i++)
                {
                    var r = replanRobots[i];
                    var newPath = replanResult.AgentPaths[i];
                    engine.LoadRobotPathWithCentering(r.Id, newPath, 0);
                }

                engine.DeadlockManager.Reset();
                engine.ResetDeadlockCheckTime();
                engine.Log($"[死锁消解成功] 局部时空协同重规划成功 ({replanResult.ElapsedMilliseconds}ms)，机群重新解冻推进！");
                return true;
            }

            // -------------------------------------------------------------
            // 第三级脱困策略：全局全量时空协同自愈 (Tier 3 保底，与手动点击多机调度按钮对齐)
            // -------------------------------------------------------------
            if (engine.Config.EnableGlobalReplanningOnDeadlock)
            {
                if (TryResolveByGlobalReplanning(engine))
                {
                    return true;
                }
            }

            engine.Log($"[死锁告警] 在线协同重规划无解，触发安全就地制动防死锁！");
            foreach (var r in replanRobots)
            {
                r.ExecuteCommand(RobotCommand.Brake());
            }
            return false;
        }

        public bool TryResolveByGlobalReplanning(SimulationEngine engine)
        {
            // 当局部死锁脱困无解时启动后台异步任务执行全图机群时空协同重规划 (Tier 3 保底自愈)。
            if (engine.MultiAgentPathPlanner == null || engine.Robots.Count == 0) return false;
            if (_isGlobalReplanningActive) return false;

            if (engine.SimulationTime - _lastGlobalReplanTime < engine.Config.GlobalReplanningCooldownSeconds)
            {
                return false;
            }

            var activeTasks = new List<AgentTask>();
            var activeRobotIds = new List<int>();
            var parkedObstacles = new HashSet<GridPoint>();

            foreach (var r in engine.Robots)
            {
                var mc = engine.GetMotionController(r.Id);
                bool isEnRoute = mc != null && mc.HasPath && !mc.IsPathCompleted && mc.CurrentPath.Count > 0;

                if (isEnRoute)
                {
                    var target = mc.CurrentPath[^1];
                    activeTasks.Add(new AgentTask(r.Id, r.ConfirmedGrid, target));
                    activeRobotIds.Add(r.Id);
                }
                else
                {
                    parkedObstacles.Add(r.ConfirmedGrid);
                }
            }

            if (activeTasks.Count == 0) return false;

            _isGlobalReplanningActive = true;
            _lastGlobalReplanTime = engine.SimulationTime;
            engine.Log($"[大规模死锁自愈] 自动启动后台异步全局协同重规划 (在途共 {activeTasks.Count} 台，物理时钟持续推进)...");

            var planner = engine.MultiAgentPathPlanner;
            var currentMap = engine.Map;
            var planOpt = new MultiAgentPlanOptions
            {
                TimeoutMilliseconds = engine.Config.GlobalReplanningTimeoutMs,
                WhcaWindowK = 18,
                EcbsSuboptimality = 1.30,
                IsDynamicBlocked = pt => parkedObstacles.Contains(pt)
            };

            System.Threading.Tasks.Task.Run(() =>
            {
                try
                {
                    var planResult = planner.Plan(currentMap, activeTasks, planOpt);

                    engine.EnqueueCommand(() =>
                    {
                        try
                        {
                            if (planResult.Success && planResult.AgentPaths != null && planResult.AgentPaths.Count == activeRobotIds.Count)
                            {
                                for (int i = 0; i < activeRobotIds.Count; i++)
                                {
                                    int rId = activeRobotIds[i];
                                    var newPath = planResult.AgentPaths[i];
                                    engine.LoadRobotPathWithCentering(rId, newPath, 0);
                                }

                                engine.DeadlockManager.Reset();
                                engine.ResetDeadlockCheckTime();
                                engine.Log($"[全局自愈成功] 后台全局协同重规划成功 ({planResult.ElapsedMilliseconds}ms)，全体在途小车重新协同推进！");
                            }
                            else
                            {
                                engine.Log($"[全局自愈提示] 后台全局协同重规划无解: {planResult.Message}，在途车辆保持安全交替避让");
                            }
                        }
                        finally
                        {
                            _isGlobalReplanningActive = false;
                        }
                    });
                }
                catch (Exception ex)
                {
                    _isGlobalReplanningActive = false;
                    engine.Log($"[全局重规划异常] {ex.Message}");
                }
            });

            return true;
        }

        public HashSet<GridPoint> GetImpassableGrids(SimulationEngine engine, int? excludeRobotId = null)
        {
            // 提取全图所有已碰撞急停、到站停靠或故障失能机器人的物理包络侵占网格集合。
            // excludeRobotId: 需排除的自身机器人编号。
            var blockedGrids = new HashSet<GridPoint>();
            float cellSize = engine.Map?.CellSizeMeters ?? 0.55f;
            int width = engine.Map?.Width ?? 30;
            int height = engine.Map?.Height ?? 30;

            foreach (var r in engine.Robots)
            {
                if (excludeRobotId.HasValue && r.Id == excludeRobotId.Value) continue;

                bool isStationary = r.LinearVelocity <= 0.05f;
                bool isStoppedOrFailed = r.MotionState == RobotMotionState.Stopped;
                var mc = engine.GetMotionController(r.Id);
                bool isPathDone = mc != null && (mc.IsPathCompleted || mc.CurrentPath.Count == 0);

                if (isStationary && (isStoppedOrFailed || isPathDone))
                {
                    blockedGrids.Add(r.ConfirmedGrid);

                    float rRadius = r.Config?.CollisionRadius ?? 0.25f;
                    int minGx = Math.Max(0, (int)Math.Floor((r.Position.X - rRadius) / cellSize));
                    int maxGx = Math.Min(width - 1, (int)Math.Floor((r.Position.X + rRadius) / cellSize));
                    int minGy = Math.Max(0, (int)Math.Floor((r.Position.Y - rRadius) / cellSize));
                    int maxGy = Math.Min(height - 1, (int)Math.Floor((r.Position.Y + rRadius) / cellSize));

                    for (int gx = minGx; gx <= maxGx; gx++)
                    {
                        for (int gy = minGy; gy <= maxGy; gy++)
                        {
                            blockedGrids.Add(new GridPoint(gx, gy));
                        }
                    }
                }
            }
            return blockedGrids;
        }

        public HashSet<GridPoint> GetDynamicObstaclesForReplanning(SimulationEngine engine, int replanningRobotId, IEnumerable<int> coReplanningRobotIds = null)
        {
            // 提取重规划时必须绝对绕开的动态硬障碍物网格集合并按当前仿真 Tick 懒加载缓存几何包络。
            // replanningRobotId: 当前执行重规划的机器人全局编号; coReplanningRobotIds: 同时参与时空协同重规划的一组机器人编号集合。
            var blocked = new HashSet<GridPoint>();
            var coReplanners = coReplanningRobotIds != null ? new HashSet<int>(coReplanningRobotIds) : new HashSet<int>();

            foreach (var kvp in engine.ReservationManager.OccupiedGrids)
            {
                if (kvp.Value != replanningRobotId && !coReplanners.Contains(kvp.Value))
                {
                    blocked.Add(kvp.Key);
                }
            }

            float cellSize = engine.Map?.CellSizeMeters ?? 0.55f;
            int width = engine.Map?.Width ?? 30;
            int height = engine.Map?.Height ?? 30;
            long currentTick = engine.Tick;

            if (_cachedObstaclesTick != currentTick)
            {
                _cachedObstaclesTick = currentTick;
                _cachedLowSpeedEnvelopes.Clear();

                foreach (var r in engine.Robots)
                {
                    if (r.LinearVelocity <= 0.2f || r.MotionState == RobotMotionState.Stopped)
                    {
                        var envelopes = new List<GridPoint> { r.ConfirmedGrid };
                        float rRadius = r.Config?.CollisionRadius ?? 0.25f;
                        int minGx = Math.Max(0, (int)Math.Floor((r.Position.X - rRadius) / cellSize));
                        int maxGx = Math.Min(width - 1, (int)Math.Floor((r.Position.X + rRadius) / cellSize));
                        int minGy = Math.Max(0, (int)Math.Floor((r.Position.Y - rRadius) / cellSize));
                        int maxGy = Math.Min(height - 1, (int)Math.Floor((r.Position.Y + rRadius) / cellSize));

                        for (int gx = minGx; gx <= maxGx; gx++)
                        {
                            for (int gy = minGy; gy <= maxGy; gy++)
                            {
                                envelopes.Add(new GridPoint(gx, gy));
                            }
                        }
                        _cachedLowSpeedEnvelopes[r.Id] = envelopes;
                    }
                }
            }

            foreach (var kvp in _cachedLowSpeedEnvelopes)
            {
                if (kvp.Key == replanningRobotId || coReplanners.Contains(kvp.Key)) continue;
                foreach (var pt in kvp.Value)
                {
                    blocked.Add(pt);
                }
            }

            return blocked;
        }

        private bool TryResolveStationaryBlockageByReplanning(DeadlockDiagnosticReport report, SimulationEngine engine)
        {
            // 当在途机器人被已到站停靠的静止小车阻塞时自动为受阻车辆执行单车动态绕障重规划。
            if (report?.StationaryBlockedAgents == null || report.StationaryBlockedAgents.Count == 0 || engine.PathPlanner == null)
            {
                return false;
            }

            bool anyReplanned = false;

            foreach (int blockedId in report.StationaryBlockedAgents)
            {
                var r = engine.GetRobot(blockedId);
                var mc = engine.GetMotionController(blockedId);
                if (r == null || mc == null || !mc.HasPath || mc.CurrentPath.Count == 0) continue;

                var goal = mc.CurrentPath[^1];
                var dynamicObstacles = GetImpassableGrids(engine, blockedId);
                var planResult = engine.PathPlanner.PlanPath(engine.Map, r.ConfirmedGrid, goal, pt => pt != goal && dynamicObstacles.Contains(pt));
                if (planResult.Success && planResult.Path != null && planResult.Path.Count > 0)
                {
                    engine.LoadRobotPathWithCentering(r.Id, planResult.Path, 0);
                    engine.Log($"[自主绕障重规划] 机器人 #{r.Id} 成功重新规划避障路径绕开停泊车 -> [{goal.X}, {goal.Y}]！");
                    anyReplanned = true;
                }
                else
                {
                    engine.Log($"[避障重规划受阻] 机器人 #{r.Id} 周围无可行绕行通道，就地等待安全释放！");
                }
            }

            if (anyReplanned)
            {
                engine.DeadlockManager.Reset();
                engine.ResetDeadlockCheckTime();
            }
            return anyReplanned;
        }

        private bool TryResolveCongestionClusterByReplanning(DeadlockDiagnosticReport report, SimulationEngine engine)
        {
            // 对无环区域性拥堵执行局部时空协同重规划。
            if (engine.SimulationTime - _lastLocalCongestionReplanTime < engine.Config.GlobalReplanningCooldownSeconds)
            {
                return false;
            }

            if (report?.CongestionClusterAgents == null || engine.MultiAgentPathPlanner == null)
            {
                return false;
            }

            var participantIds = report.CongestionClusterAgents
                .Distinct()
                .Take(engine.Config.CongestionClusterMaximumRobots)
                .ToList();
            if (participantIds.Count < engine.Config.CongestionClusterMinimumRobots)
            {
                return false;
            }

            var tasks = new List<AgentTask>();
            foreach (int robotId in participantIds)
            {
                var robot = engine.GetRobot(robotId);
                var controller = engine.GetMotionController(robotId);
                if (robot == null || controller == null || !controller.HasPath || controller.IsPathCompleted)
                {
                    continue;
                }

                tasks.Add(new AgentTask(robotId, robot.ConfirmedGrid, controller.CurrentPath[^1]));
            }

            if (tasks.Count < engine.Config.CongestionClusterMinimumRobots)
            {
                return false;
            }

            var participantSet = new HashSet<int>(tasks.Select(task => task.AgentId));
            var obstacles = GetDynamicObstaclesForReplanning(engine, -1, participantSet);
            var result = engine.MultiAgentPathPlanner.Plan(engine.Map, tasks, new MultiAgentPlanOptions
            {
                TimeoutMilliseconds = 1500,
                WhcaWindowK = 18,
                EcbsSuboptimality = 1.30,
                IsDynamicBlocked = point => obstacles.Contains(point)
            });

            if (!result.Success || result.AgentPaths == null || result.AgentPaths.Count != tasks.Count)
            {
                return false;
            }

            for (int index = 0; index < tasks.Count; index++)
            {
                engine.LoadRobotPathWithCentering(tasks[index].AgentId, result.AgentPaths[index], 0);
            }

            engine.DeadlockManager.Reset();
            engine.ResetDeadlockCheckTime();
            _lastLocalCongestionReplanTime = engine.SimulationTime;
            engine.Log($"[拥堵簇协同疏解成功] {tasks.Count} 台机器人完成局部时空协同重规划 ({result.ElapsedMilliseconds}ms)。");
            return true;
        }

        private bool TryResolveLongWaitBlockageByReplanning(DeadlockDiagnosticReport report, SimulationEngine engine)
        {
            // 当在途机器人等待前方授权超时时触发应急单车自主绕障重规划以避开拥堵区。
            if (report?.LongWaitBlockedAgents == null || report.LongWaitBlockedAgents.Count == 0 || engine.PathPlanner == null)
            {
                return false;
            }

            bool anyReplanned = false;

            foreach (int blockedId in report.LongWaitBlockedAgents)
            {
                var r = engine.GetRobot(blockedId);
                var mc = engine.GetMotionController(blockedId);
                if (r == null || mc == null || !mc.HasPath || mc.CurrentPath.Count == 0) continue;

                var goal = mc.CurrentPath[^1];
                var dynamicObstacles = GetDynamicObstaclesForReplanning(engine, blockedId);
                var planResult = engine.PathPlanner.PlanPath(engine.Map, r.ConfirmedGrid, goal, pt => pt != goal && dynamicObstacles.Contains(pt));
                if (planResult.Success && planResult.Path != null && planResult.Path.Count > 0)
                {
                    engine.LoadRobotPathWithCentering(r.Id, planResult.Path, 0);
                    engine.Log($"[长等待应急绕障成功] 机器人 #{r.Id} 等待授权超时，成功重规划避让路径绕开前方拥堵区 -> [{goal.X}, {goal.Y}]！");
                    anyReplanned = true;
                }
                else
                {
                    engine.Log($"[长等待应急绕障受阻] 机器人 #{r.Id} 周围无旁路通道，继续保持安全制动！");
                }
            }

            if (anyReplanned)
            {
                engine.DeadlockManager.Reset();
                engine.ResetDeadlockCheckTime();
                return true;
            }

            if (engine.Config.EnableGlobalReplanningOnDeadlock)
            {
                return TryResolveByGlobalReplanning(engine);
            }

            return false;
        }
    }
}
