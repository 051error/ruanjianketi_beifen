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
        private long _cachedObstaclesTick = -1;
        private readonly Dictionary<int, List<GridPoint>> _cachedLowSpeedEnvelopes = new Dictionary<int, List<GridPoint>>();

        private static bool IsRobotProtectedInWaitingZone(SimulatedRobot robot, SimulationEngine engine)
        {
            // 校验指定小车是否处于等待区内部（持有免死金牌，严禁死锁干预）。
            if (robot == null || engine?.Map?.WaitingStations == null) return false;
            return engine.Map.WaitingStations.Any(s => s.Position == robot.ConfirmedGrid);
        }

        private static (int[] RowLoads, int[] ColLoads) GetLaneCongestionLoads(SimulationEngine engine, int excludeRobotId)
        {
            if (engine?.Map == null || engine.Robots == null) return (null, null);
            var rowLoads = new int[engine.Map.Height];
            var colLoads = new int[engine.Map.Width];
            foreach (var other in engine.Robots)
            {
                if (other.Id != excludeRobotId)
                {
                    var pt = other.ConfirmedGrid;
                    if (pt.Y >= 0 && pt.Y < engine.Map.Height) rowLoads[pt.Y]++;
                    if (pt.X >= 0 && pt.X < engine.Map.Width) colLoads[pt.X]++;
                }
            }
            return (rowLoads, colLoads);
        }

        private static NavigationConstraint GetEffectiveNavigationConstraint(int robotId, SimulationEngine engine)
        {
            // 获取小车的有效导航约束；若处于返航状态 (MovingToWait)，动态合并等待区防跨区借道与出站走廊禁行约束。
            var existing = engine.GetNavigationConstraint(robotId);
            var robot = engine.GetRobot(robotId);
            var router = engine.WaitingRouter;

            if (robot != null && robot.SortingStage == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.MovingToWait && router != null)
            {
                int? lockedBlockId = engine.SortingCoordinator?.GetAssignedReturnBlockId(robotId);
                var forbidden = new HashSet<GridPoint>(router.OutboundCorridorGrids);
                if (existing?.ForbiddenGrids != null)
                {
                    forbidden.UnionWith(existing.ForbiddenGrids);
                }
                if (lockedBlockId.HasValue)
                {
                    forbidden.UnionWith(router.GetForbiddenGridsForBlock(lockedBlockId.Value));
                }
                return new NavigationConstraint(NavigationIntent.ReturnToWaiting, forbidden);
            }

            return existing;
        }

        public bool TryResolve(DeadlockDiagnosticReport report, SimulationEngine engine)
        {
            // 极简工业级死锁自愈分发：仅在存在活动死锁或严重拥堵时精准分发执行。
            // report: 死锁诊断分析报告; engine: 当前仿真引擎实例。
            if (report == null || engine == null || !report.IsDeadlockActive) return false;

            return report.Status switch
            {
                DeadlockStatus.NeedGlobalReplanning => TryResolveDeadlockByReplanning(report, engine),
                DeadlockStatus.StationaryBlockage => TryResolveStationaryBlockageByReplanning(report, engine),
                DeadlockStatus.CongestionCluster => TryResolveCongestionClusterByReplanning(report, engine),
                DeadlockStatus.CascadingLongWaitBlockage => TryResolveLongWaitBlockageByReplanning(report, engine),
                _ => false
            };
        }

        public bool TryResolveBySingleRobotBypass(DeadlockDiagnosticReport report, SimulationEngine engine)
        {
            // 工业级极速单车侧向绕障自愈：优先为最易侧向变道的外围/受阻车辆规划避障旁路，毫秒级打破僵局。
            // report: 死锁诊断分析报告; engine: 当前仿真引擎实例。
            if (engine?.PathPlanner == null || report == null) return false;

            var candidateRobotIds = new List<int>();

            // 1. 优先收集死锁环评估的最优破环牺牲车与环上智能体
            if (report.DeadlockCycles != null)
            {
                foreach (var cycle in report.DeadlockCycles)
                {
                    if (cycle.BestVictimAgentId > 0 && !candidateRobotIds.Contains(cycle.BestVictimAgentId))
                    {
                        candidateRobotIds.Add(cycle.BestVictimAgentId);
                    }
                    foreach (int aid in cycle.Agents)
                    {
                        if (!candidateRobotIds.Contains(aid)) candidateRobotIds.Add(aid);
                    }
                }
            }

            // 2. 收集长等待车辆、停泊车阻挡车辆与拥堵簇车辆
            if (report.StationaryBlockedAgents != null)
            {
                foreach (int id in report.StationaryBlockedAgents)
                {
                    if (!candidateRobotIds.Contains(id)) candidateRobotIds.Add(id);
                }
            }
            if (report.LongWaitBlockedAgents != null)
            {
                foreach (int id in report.LongWaitBlockedAgents)
                {
                    if (!candidateRobotIds.Contains(id)) candidateRobotIds.Add(id);
                }
            }
            if (report.CongestionClusterAgents != null)
            {
                foreach (int id in report.CongestionClusterAgents)
                {
                    if (!candidateRobotIds.Contains(id)) candidateRobotIds.Add(id);
                }
            }

            if (candidateRobotIds.Count == 0) return false;

            // 逐个尝试为候选车辆规划侧向绕障旁路 (通常第 1 台或第 2 台外围车辆就能在 0.5ms 内成功脱困)
            foreach (int robotId in candidateRobotIds)
            {
                var r = engine.GetRobot(robotId);
                var mc = engine.GetMotionController(robotId);
                if (r == null || mc == null || !mc.HasPath || mc.CurrentPath.Count == 0) continue;
                var navigationConstraint = GetEffectiveNavigationConstraint(robotId, engine);

                // 处于等待区内的小车严禁执行自主绕障重规划
                if (IsRobotProtectedInWaitingZone(r, engine)) continue;

                var goal = mc.CurrentPath[^1];
                if (r.ConfirmedGrid == goal) continue;

                // 仅将参与阻塞或停滞的其他小车实际网格及本车禁行区域作为障碍物，绝不虚假膨胀封死侧向逃逸旁路
                var blockedByOthers = new HashSet<GridPoint>(GetImpassableGrids(engine, robotId));
                if (navigationConstraint != null)
                {
                    blockedByOthers.UnionWith(navigationConstraint.ForbiddenGrids);
                }
                foreach (int otherId in candidateRobotIds)
                {
                    if (otherId != robotId)
                    {
                        var otherRobot = engine.GetRobot(otherId);
                        if (otherRobot != null) blockedByOthers.Add(otherRobot.ConfirmedGrid);
                    }
                }
                if (mc.AuthorizedIndex + 1 < mc.CurrentPath.Count)
                {
                    blockedByOthers.Add(mc.CurrentPath[mc.AuthorizedIndex + 1]);
                }

                IReadOnlyList<GridPoint> path = null;
                // 单车侧向自主动态绕障：直接使用轻量极速单智能体 A* 算法求解，耗时 < 0.3ms
                if (engine.PathPlanner != null)
                {
                    var (sRowLoads, sColLoads) = GetLaneCongestionLoads(engine, robotId);
                    var singleResult = engine.PathPlanner.PlanPath(engine.Map, r.ConfirmedGrid, goal, pt => pt != goal && blockedByOthers.Contains(pt), null, false, null, null, true, sRowLoads, sColLoads);
                    if (singleResult.Success && singleResult.Path?.Count > 1)
                    {
                        path = singleResult.Path;
                    }
                }

                if (path != null && path.Count > 1)
                {
                    engine.LoadRobotPathWithCentering(robotId, path, 0, navigationConstraint);
                    engine.DeadlockManager.ResetCycle(candidateRobotIds, robotId, engine.SimulationTime);
                    engine.ResetDeadlockCheckTime();
                    bool isStationaryBlocked = report.StationaryBlockedAgents != null && report.StationaryBlockedAgents.Contains(robotId);
                    bool isLongWaitBlocked = report.LongWaitBlockedAgents != null && report.LongWaitBlockedAgents.Contains(robotId);
                    if (isStationaryBlocked)
                    {
                        engine.Log($"[自主绕障重规划] 机器人 #{robotId} 成功重新规划避障路径绕开停泊车 -> [{goal.X}, {goal.Y}]！");
                    }
                    else if (isLongWaitBlocked)
                    {
                        engine.Log($"[长等待应急绕障成功] 机器人 #{robotId} 等待授权超时，成功重规划避让路径绕开前方拥堵区 -> [{goal.X}, {goal.Y}]！");
                    }
                    else
                    {
                        engine.Log($"[外围单车破环成功] 成功调度小车 #{robotId} 侧向避让，通道瞬间打破，机群全线自发疏通！");
                    }
                    return true;
                }
            }

            return false;
        }

        public bool TryResolveDeadlockByReplanning(DeadlockDiagnosticReport report, SimulationEngine engine)
        {
            // 检测到死锁环时优先调度外围单车破环避让，失败时后备执行多智能体时空协同重规划。
            if (report?.DeadlockCycles == null || report.DeadlockCycles.Count == 0 || engine.MultiAgentPathPlanner == null)
            {
                return false;
            }

            // -------------------------------------------------------------
            // Tier 0 专属策略：等待区内部互锁死锁极速就地转正 (Waiting-Zone Early Settlement)
            // -------------------------------------------------------------
            if (engine.SortingCoordinator != null && engine.WaitingRouter != null)
            {
                foreach (var cycle in report.DeadlockCycles)
                {
                    foreach (int rId in cycle.Agents)
                    {
                        var r = engine.GetRobot(rId);
                        if (r != null &&
                            r.SortingStage == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.MovingToWait &&
                            engine.WaitingRouter.IsInWaitingZone(r.ConfirmedGrid))
                        {
                            if (engine.SortingCoordinator.TrySettleRobotInWaitingZone(rId, engine))
                            {
                                engine.DeadlockManager.ResetCycle(cycle.Agents, rId, engine.SimulationTime);
                                engine.ResetDeadlockCheckTime();
                                engine.Log($"[等待区互锁极速自愈] 机器人 #{rId} 在等待区遭遇互锁，成功就地转正为待命排队车，死锁环瞬间瓦解！");
                                return true;
                            }
                        }
                    }
                }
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
                    if (IsRobotProtectedInWaitingZone(victimRobot, engine)) continue;

                    var victimConstraint = GetEffectiveNavigationConstraint(victimId, engine);
                    var victimMc = engine.GetMotionController(victimId);
                    if (victimRobot != null && victimMc != null && victimMc.HasPath && victimMc.CurrentPath.Count > 0)
                    {
                        var target = victimMc.CurrentPath[^1];
                        if (victimRobot.ConfirmedGrid == target) continue;

                        var blockedByOthers = new HashSet<GridPoint>(GetImpassableGrids(engine, victimId));
                        if (victimConstraint != null)
                        {
                            blockedByOthers.UnionWith(victimConstraint.ForbiddenGrids);
                        }
                        foreach (int otherId in cycle.Agents)
                        {
                            if (otherId != victimId)
                            {
                                var otherRobot = engine.GetRobot(otherId);
                                if (otherRobot != null) blockedByOthers.Add(otherRobot.ConfirmedGrid);
                            }
                        }
                        // 核心：强制将当前死锁冲突栅格以及小车正受阻无法进入的下一步栅格纳入避让障碍，确保规划出的新路径真正属于侧向绕障而不是重走老路
                        foreach (var rel in cycle.Relations.Where(r => r.WaitingAgent == victimId))
                        {
                            blockedByOthers.Add(rel.ConflictGrid);
                        }
                        if (victimMc.AuthorizedIndex + 1 < victimMc.CurrentPath.Count)
                        {
                            blockedByOthers.Add(victimMc.CurrentPath[victimMc.AuthorizedIndex + 1]);
                        }

                        var (vRowLoads, vColLoads) = GetLaneCongestionLoads(engine, victimId);
                        var singleResult = engine.PathPlanner.PlanPath(engine.Map, victimRobot.ConfirmedGrid, target, pt => pt != target && blockedByOthers.Contains(pt), null, false, null, null, true, vRowLoads, vColLoads);
                        if (singleResult.Success && singleResult.Path != null && singleResult.Path.Count > 1)
                        {
                            engine.LoadRobotPathWithCentering(victimId, singleResult.Path, 0, victimConstraint);

                            engine.DeadlockManager.ResetCycle(cycle.Agents, victimId, engine.SimulationTime);
                            engine.ResetDeadlockCheckTime();
                            engine.Log($"[外围单车破环成功] 成功调度外围边缘小车 #{victimId} 侧向避让，死锁环瞬间打破，机群全线自发疏通！");
                            return true;
                        }
                    }
                }
            }

            // -------------------------------------------------------------
            // 第一级增强策略：死锁队列后方长等待排队车辆主动分流绕障 (Queue Detour Bypass)
            // -------------------------------------------------------------
            if (report.LongWaitBlockedAgents != null && report.LongWaitBlockedAgents.Count > 0)
            {
                foreach (int queueRobotId in report.LongWaitBlockedAgents)
                {
                    var qr = engine.GetRobot(queueRobotId);
                    var qmc = engine.GetMotionController(queueRobotId);
                    if (qr == null || qmc == null || !qmc.HasPath || qmc.CurrentPath.Count == 0) continue;
                    var qConstraint = GetEffectiveNavigationConstraint(queueRobotId, engine);

                    // 处于等待区内的小车严禁执行自主绕障重规划
                    if (IsRobotProtectedInWaitingZone(qr, engine)) continue;

                    var qTarget = qmc.CurrentPath[^1];
                    if (qr.ConfirmedGrid == qTarget) continue;

                    var blockedByOthers = new HashSet<GridPoint>(GetImpassableGrids(engine, queueRobotId));
                    if (qConstraint != null)
                    {
                        blockedByOthers.UnionWith(qConstraint.ForbiddenGrids);
                    }
                    foreach (var c in report.DeadlockCycles)
                    {
                        foreach (int aid in c.Agents)
                        {
                            var deadlockedRobot = engine.GetRobot(aid);
                            if (deadlockedRobot != null) blockedByOthers.Add(deadlockedRobot.ConfirmedGrid);
                        }
                    }
                    foreach (int otherQueueId in report.LongWaitBlockedAgents)
                    {
                        if (otherQueueId != queueRobotId)
                        {
                            var otherQueueRobot = engine.GetRobot(otherQueueId);
                            if (otherQueueRobot != null) blockedByOthers.Add(otherQueueRobot.ConfirmedGrid);
                        }
                    }

                    var (qRowLoads, qColLoads) = GetLaneCongestionLoads(engine, queueRobotId);
                    var queueBypassResult = engine.PathPlanner?.PlanPath(engine.Map, qr.ConfirmedGrid, qTarget, pt => pt != qTarget && blockedByOthers.Contains(pt), null, false, null, null, true, qRowLoads, qColLoads);
                    if (queueBypassResult != null && queueBypassResult.Success && queueBypassResult.Path != null && queueBypassResult.Path.Count > 1)
                    {
                        engine.LoadRobotPathWithCentering(queueRobotId, queueBypassResult.Path, 0, qConstraint);
                        engine.Log($"[排队车辆主动分流] 排队小车 #{queueRobotId} 等待前方死锁区域过久，成功重规划备选绕行路径 -> [{qTarget.X}, {qTarget.Y}]！");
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
            if (report.LongWaitBlockedAgents != null)
            {
                foreach (int queueId in report.LongWaitBlockedAgents)
                {
                    if (involvedRobotIds.Count >= engine.Config.CongestionClusterMaximumRobots) break;
                    involvedRobotIds.Add(queueId);
                }
            }

            var replanTasks = new List<AgentTask>();
            var replanRobots = new List<SimulatedRobot>();
            foreach (int rId in involvedRobotIds)
            {
                var r = engine.GetRobot(rId);
                if (IsRobotProtectedInWaitingZone(r, engine)) continue;
                var mc = engine.GetMotionController(rId);
                if (r != null && mc != null && mc.HasPath && mc.CurrentPath.Count > 0)
                {
                    var target = mc.CurrentPath[^1];
                    if (r.ConfirmedGrid != target)
                    {
                        replanTasks.Add(new AgentTask(r.Id, r.ConfirmedGrid, target));
                        replanRobots.Add(r);
                    }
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
            foreach (var task in replanTasks)
            {
                var constraint = GetEffectiveNavigationConstraint(task.AgentId, engine);
                if (constraint?.ForbiddenGrids != null)
                {
                    dynamicObstaclesForMa.UnionWith(constraint.ForbiddenGrids);
                }
            }
            if (engine.Config.EnableBackgroundWorker)
            {
                var planner = engine.MultiAgentPathPlanner;
                var currentMap = engine.Map;
                var rowLoads = new int[currentMap.Height];
                var colLoads = new int[currentMap.Width];
                foreach (var otherRobot in engine.Robots)
                {
                    var pt = otherRobot.ConfirmedGrid;
                    if (pt.Y >= 0 && pt.Y < currentMap.Height) rowLoads[pt.Y]++;
                    if (pt.X >= 0 && pt.X < currentMap.Width) colLoads[pt.X]++;
                }

                var planOpt = new MultiAgentPlanOptions
                {
                    TimeoutMilliseconds = 1500,
                    WhcaWindowK = 18,
                    EcbsSuboptimality = 1.30,
                    EnableDirectionalParityFlow = true,
                    LaneRowCongestionLoads = rowLoads,
                    LaneColCongestionLoads = colLoads,
                    IsDynamicBlocked = pt => dynamicObstaclesForMa.Contains(pt)
                };

                RcsPlanningDispatcher.Default.EnqueuePlanningTask(() =>
                {
                    var res = planner.Plan(currentMap, replanTasks, planOpt);
                    engine.EnqueueCommand(() =>
                    {
                        if (res.Success && res.AgentPaths != null && res.AgentPaths.Count == replanRobots.Count)
                        {
                            for (int i = 0; i < replanRobots.Count; i++)
                            {
                                var rConstraint = GetEffectiveNavigationConstraint(replanRobots[i].Id, engine);
                                engine.LoadRobotPathWithCentering(replanRobots[i].Id, res.AgentPaths[i], 0, rConstraint);
                            }
                            engine.DeadlockManager.Reset();
                            engine.ResetDeadlockCheckTime();
                            engine.Log($"[死锁消解成功] 后台局部时空协同重规划成功 ({res.ElapsedMilliseconds}ms)，机群重新解冻推进！");
                        }
                    });
                }, priority: PlanningWorkPriority.Critical, maxQueueWaitMilliseconds: 800.0);
                return true;
            }

            var replanResult = engine.MultiAgentPathPlanner.Plan(engine.Map, replanTasks, new MultiAgentPlanOptions
            {
                TimeoutMilliseconds = 1500,
                WhcaWindowK = 18,
                EcbsSuboptimality = 1.30,
                EnableDirectionalParityFlow = true,
                IsDynamicBlocked = pt => dynamicObstaclesForMa.Contains(pt)
            });

            if (replanResult.Success && replanResult.AgentPaths != null && replanResult.AgentPaths.Count == replanRobots.Count)
            {
                for (int i = 0; i < replanRobots.Count; i++)
                {
                    var r = replanRobots[i];
                    var newPath = replanResult.AgentPaths[i];
                    var rConstraint = GetEffectiveNavigationConstraint(r.Id, engine);
                    engine.LoadRobotPathWithCentering(r.Id, newPath, 0, rConstraint);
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

            engine.Log($"[死锁诊断] 在线协同重规划暂时无解，保持在当前安全网格交替等待通行。");
            return false;
        }

        public bool TryResolveByGlobalReplanning(SimulationEngine engine)
        {
            // 当局部死锁脱困无解时启动后台异步任务执行全图机群时空协同重规划 (Tier 3 保底自愈)。
            Console.WriteLine($"[DEBUG TryResolveByGlobalReplanning CALL STACK]\n{Environment.StackTrace}");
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

                // 处于等待区内的小车持有单向流水线免死金牌，绝对严禁被全局重规划清洗，直接作为已停泊硬障碍保护其路权
                if (IsRobotProtectedInWaitingZone(r, engine))
                {
                    parkedObstacles.Add(r.ConfirmedGrid);
                    continue;
                }

                if (isEnRoute)
                {
                    var target = mc.CurrentPath[^1];
                    if (r.ConfirmedGrid != target)
                    {
                        activeTasks.Add(new AgentTask(r.Id, r.ConfirmedGrid, target));
                        activeRobotIds.Add(r.Id);
                    }
                    else
                    {
                        parkedObstacles.Add(r.ConfirmedGrid);
                    }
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
                EnableDirectionalParityFlow = true,
                IsDynamicBlocked = pt => parkedObstacles.Contains(pt)
            };

            RcsPlanningDispatcher.Default.EnqueuePlanningTask(() =>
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
                                    var rConstraint = GetEffectiveNavigationConstraint(rId, engine);
                                    engine.LoadRobotPathWithCentering(rId, newPath, 0, rConstraint);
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
            }, priority: PlanningWorkPriority.Critical, maxQueueWaitMilliseconds: 800.0);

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
            // report: 死锁诊断分析报告; engine: 当前仿真引擎实例。
            return TryResolveBySingleRobotBypass(report, engine);
        }

        private bool TryResolveCongestionClusterByReplanning(DeadlockDiagnosticReport report, SimulationEngine engine)
        {
            // 对无环区域性拥堵优先执行单车极速侧向绕行解脱。
            // report: 死锁诊断分析报告; engine: 当前仿真引擎实例。
            return TryResolveBySingleRobotBypass(report, engine);
        }

        private bool TryResolveLongWaitBlockageByReplanning(DeadlockDiagnosticReport report, SimulationEngine engine)
        {
            // 当在途机器人等待前方授权超时时触发应急单车自主绕障重规划以避开拥堵区。
            // report: 死锁诊断分析报告; engine: 当前仿真引擎实例。
            return TryResolveBySingleRobotBypass(report, engine);
        }
    }
}
