using System;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Motion;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Traffic;

namespace WarehouseGridSimulation.Core.Planning
{
    /// <summary>
    /// 导航规划与航段装载服务 (NavigationService)。
    /// 统一负责机器人几何中心偏位对齐归正、包络相交锁申请、旧预约彻底清除以及单机/多机路径规划与下发。
    /// </summary>
    public class NavigationService
    {
        public bool LoadRobotPathWithCentering(
            int robotId,
            IReadOnlyList<GridPoint> path,
            int? initialAuthorizedIndex,
            SimulationEngine engine,
            NavigationConstraint constraint = null)
        {
            // 为机器人装载导航路径并根据当前物理坐标执行偏位几何中心归正对齐。
            // robotId: 目标机器人全局唯一编号; path: 规划下发的离散路径栅格序列; initialAuthorizedIndex: 可选的初始授权步数索引; engine: 当前仿真引擎实例。
            if (path == null || path.Count == 0 || engine == null) return false;
            var activeConstraint = constraint;
            if (activeConstraint != null)
            {
                bool violates = (path.Count > 2 && path.Skip(1).Take(path.Count - 2).Any(activeConstraint.IsForbidden)) ||
                                (activeConstraint.IsForbidden(path[^1]) && (engine.Map?.WaitingStations == null || !engine.Map.WaitingStations.Any(s => s.Position == path[^1])));
                if (violates) return false;
            }

            // 等待区防跨区借道门禁：返航小车（ReturnToWaiting）若目标终点属于某个等待区块，严禁其路径包含任何非目标等待区块的网格
            bool isReturnToWaitingFlow = constraint?.Intent == NavigationIntent.ReturnToWaiting;
            if (isReturnToWaitingFlow)
            {
                var router = engine.WaitingRouter;
                if (router != null && router.IsInWaitingZone(path[^1]))
                {
                    var targetBlock = router.GetBlockByGrid(path[^1]);
                    if (targetBlock != null)
                    {
                        bool crossesOtherWaitingBlock = path.Any(pt => router.IsInWaitingZone(pt) && !targetBlock.GridSet.Contains(pt));
                        if (crossesOtherWaitingBlock)
                        {
                            return false;
                        }
                    }
                }
            }
            if (engine.RobotManager.IsManualOverrideActive(robotId) || engine.RobotManager.IsManualExitAwaitingConfirmation(robotId)) return false;

            engine.RobotManager.AdvanceRobotPathSessionVersion(robotId);
            engine.SetNavigationConstraint(robotId, null);
            if (constraint != null) engine.SetNavigationConstraint(robotId, constraint);

            var robot = engine.GetRobot(robotId);
            var controller = engine.GetMotionController(robotId);
            if (robot == null || controller == null) return false;

            float cellSize = engine.Map?.CellSizeMeters ?? 0.55f;
            GridPoint currentConfirmed = robot.ConfirmedGrid;

            // 检查机器人当前物理位置与所在栅格几何中心的世界欧氏距离偏差 (收紧对齐门限至 0.015m)
            float centerX = (currentConfirmed.X + 0.5f) * cellSize;
            float centerY = (currentConfirmed.Y + 0.5f) * cellSize;
            float offsetFromCenter = robot.Position.DistanceTo(centerX, centerY);

            bool isOffCenter = offsetFromCenter > 0.015f;
            int startTargetIdx = isOffCenter ? 0 : 1;

            // 关键：装载新路径前无条件彻底释放该车在先前路径上的所有历史预约栅格与边锁，杜绝遗留僵尸锁导致死锁
            engine.ReservationManager.ReleaseRobotReservations(robotId, currentConfirmed);

            if (isOffCenter && engine.Map != null)
            {
                // 偏位或交汇处：安全锁定物理包络相交栅格
                var overlappingGrids = GridReservationManager.GetOverlappingGrids(
                    robot.Position.X, robot.Position.Y, robot.Config.CollisionRadius, cellSize);
                var validCandidates = overlappingGrids
                    .Where(g => engine.Map.IsInside(g) && !engine.Map.IsObstacle(g))
                    .ToList();
                if (validCandidates.Count > 0)
                {
                    engine.ReservationManager.TryAcquireMultiGridOverlapLock(robotId, validCandidates, out _);
                }
            }

            int authIndex = initialAuthorizedIndex ?? ((engine.Robots.Count <= 1) ? path.Count - 1 : 0);
            controller.SetPath(path, initialAuthorizedIndex: authIndex, startTargetIndex: startTargetIdx);

            // 若属于单机独占模式，全量申请路径步授权
            if (engine.Robots.Count <= 1 && authIndex > 0)
            {
                for (int i = 0; i < path.Count - 1; i++)
                {
                    engine.ReservationManager.TryAcquireStepAuthorization(robotId, path[i], path[i + 1], out _);
                }
            }

            return true;
        }

        public NavigationResult NavigateRobot(
            int robotId,
            GridPoint target,
            IPathPlanner customPlanner,
            SimulationEngine engine)
        {
            // 为指定机器人规划并下发导航路径并自动启动仿真推进。
            // target: 导航目标网格坐标; customPlanner: 可选的定制路径规划器。
            if (engine == null) return NavigationResult.Fail("仿真引擎未就绪");
            if (engine.Map == null) return NavigationResult.Fail("地图未初始化");
            if (!engine.Map.IsInside(target)) return NavigationResult.Fail($"目标点 [{target.X}, {target.Y}] 超出地图范围");
            if (engine.Map.IsObstacle(target)) return NavigationResult.Fail($"目标点 [{target.X}, {target.Y}] 位于障碍物内");

            var robot = engine.GetRobot(robotId);
            if (robot == null) return NavigationResult.Fail($"未找到编号为 #{robotId} 的机器人");

            var controller = engine.GetMotionController(robotId);
            if (controller == null) return NavigationResult.Fail($"未找到机器人 #{robotId} 的运动控制器");

            float cellSize = engine.Map.CellSizeMeters;
            float confirmedCenterX = (robot.ConfirmedGrid.X + 0.5f) * cellSize;
            float confirmedCenterY = (robot.ConfirmedGrid.Y + 0.5f) * cellSize;
            float offsetFromConfirmed = robot.Position.DistanceTo(confirmedCenterX, confirmedCenterY);

            bool isOffCenter = offsetFromConfirmed > robot.Config.PositionTolerance;
            GridPoint startGrid = robot.ConfirmedGrid;

            if (isOffCenter)
            {
                // 机器人处于非中心偏位或田字格交汇处：启动安全交叠加锁与就近归正
                var overlappingGrids = GridReservationManager.GetOverlappingGrids(
                    robot.Position.X, robot.Position.Y, robot.Config.CollisionRadius, cellSize);

                var validCandidates = overlappingGrids
                    .Where(g => engine.Map.IsInside(g) && !engine.Map.IsObstacle(g))
                    .ToList();

                if (validCandidates.Count > 0)
                {
                    if (!engine.ReservationManager.TryAcquireMultiGridOverlapLock(robotId, validCandidates, out string overlapFail))
                    {
                        return NavigationResult.Fail($"机器人处于交汇区域，安全包络锁定失败: {overlapFail}");
                    }

                    // 启发式择优归正锚点：优先朝向目标终点、次选欧氏距离最近且未被其他车占用的候选网格
                    startGrid = validCandidates
                        .Where(g => engine.ReservationManager.CanEnterGrid(robotId, g, out _))
                        .OrderBy(g => Math.Abs(g.X - target.X) + Math.Abs(g.Y - target.Y))
                        .ThenBy(g => robot.Position.DistanceTo((g.X + 0.5f) * cellSize, (g.Y + 0.5f) * cellSize))
                        .FirstOrDefault();

                    if (startGrid == GridPoint.Empty)
                    {
                        startGrid = validCandidates[0];
                    }
                }
            }

            if (startGrid == target && (!isOffCenter && (controller.IsPathCompleted || !controller.HasPath)))
            {
                return NavigationResult.Fail("机器人当前已处于目标点网格！");
            }

            var planner = customPlanner ?? engine.PathPlanner;
            if (planner == null)
            {
                return NavigationResult.Fail("未配置有效的路径规划算法");
            }

            var impassable = engine.GetImpassableGrids(robotId);
            var planResult = planner.PlanPath(engine.Map, startGrid, target, pt => pt != target && impassable.Contains(pt));
            if (!planResult.Success || planResult.Path == null || planResult.Path.Count == 0)
            {
                return NavigationResult.Fail(string.IsNullOrEmpty(planResult.ErrorMessage) ? "未找到到达目标点的连通路径！" : planResult.ErrorMessage);
            }

            LoadRobotPathWithCentering(robotId, planResult.Path, null, engine);

            if (!engine.IsRunning || engine.IsPaused)
            {
                engine.Start();
            }

            engine.ResetCollisionStats();
            engine.PublishSnapshot();
            return NavigationResult.Ok(planResult.Path, $"成功启动导航 -> [{target.X}, {target.Y}]");
        }

        public bool CancelNavigation(int robotId, SimulationEngine engine)
        {
            // 取消指定机器人的当前导航路径并下发制动信号。
            if (engine == null) return false;
            var robot = engine.GetRobot(robotId);
            if (robot == null) return false;

            var controller = engine.GetMotionController(robotId);
            controller?.ClearPath();

            engine.ReservationManager.ReleaseRobotReservations(robotId, robot.ConfirmedGrid);
            engine.SetNavigationConstraint(robotId, null);
            robot.ExecuteCommand(RobotCommand.Brake());
            engine.PublishSnapshot();
            return true;
        }

        public MultiAgentPlanResult PlanMultiAgentPaths(
            IReadOnlyList<AgentTask> tasks,
            MultiAgentPlanOptions options,
            SimulationEngine engine)
        {
            // 为多机器人机群规划无时空冲突的协同路径。
            // tasks: 各智能体起终点任务列表; options: 可选的多机规划参数。
            if (engine?.Map == null) return MultiAgentPlanResult.Fail("地图未初始化");
            if (engine.MultiAgentPathPlanner == null) return MultiAgentPlanResult.Fail("未配置多智能体路径规划器");
            return engine.MultiAgentPathPlanner.Plan(engine.Map, tasks, options);
        }

        public void HandleCollisionStopAndRecovery(int robotId, SimulationEngine engine)
        {
            // 对发生碰撞的涉事机器人执行局部安全急停并释放前方未通行预约，保留终点目标自愈重走。
            // robotId: 发生碰撞的机器人全局编号; engine: 当前仿真引擎实例。
            if (engine == null) return;
            var robot = engine.GetRobot(robotId);
            if (robot == null) return;

            robot.HasCollided = true;
            robot.EmergencyStop();

            GridPoint? originalGoal = null;
            var controller = engine.GetMotionController(robotId);
            if (controller != null && controller.HasPath && controller.CurrentPath.Count > 0)
            {
                originalGoal = controller.CurrentPath[^1];
            }

            engine.ReservationManager.ReleaseRobotReservations(robotId, robot.ConfirmedGrid);

            if (originalGoal.HasValue && originalGoal.Value != robot.ConfirmedGrid && engine.PathPlanner != null && engine.Map != null)
            {
                var dynamicObstacles = engine.GetDynamicObstaclesForReplanning(robotId);
                var constraint = engine.GetNavigationConstraint(robotId);
                var planResult = engine.PathPlanner.PlanPath(
                    engine.Map,
                    robot.ConfirmedGrid,
                    originalGoal.Value,
                    pt => pt != originalGoal.Value && (dynamicObstacles.Contains(pt) || (constraint != null && constraint.IsForbidden(pt))),
                    null,
                    false,
                    null,
                    null,
                    true);
                if (planResult.Success && planResult.Path != null && planResult.Path.Count > 0)
                {
                    LoadRobotPathWithCentering(robotId, planResult.Path, 0, engine, constraint);
                    return;
                }
            }

            controller?.ClearPath();
        }
    }
}
