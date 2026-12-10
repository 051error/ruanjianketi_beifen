using System;
using System.Collections.Generic;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;

namespace WarehouseGridSimulation.Core.Planning
{
    /// <summary>
    /// 标准四方向栅格 A* 路径规划器。
    /// 包含严格的结果校验：
    /// - 起终点合法性校验；
    /// - 连续性校验 (相连节点必为曼哈顿邻居)；
    /// - 无障碍穿透校验。
    /// </summary>
    public class AStarPlanner : IPathPlanner
    {
        private static readonly GridPoint[] Directions = new[]
        {
            new GridPoint(0, -1), // 上
            new GridPoint(1, 0),  // 右
            new GridPoint(0, 1),  // 下
            new GridPoint(-1, 0)  // 左
        };

        public PathPlanResult PlanPath(
            GridMap map,
            GridPoint start,
            GridPoint goal,
            Func<GridPoint, bool> isDynamicBlocked = null)
        {
            return PlanPath(map, start, goal, isDynamicBlocked, null, true);
        }

        public PathPlanResult PlanPath(
            GridMap map,
            GridPoint start,
            GridPoint goal,
            Func<GridPoint, bool> isDynamicBlocked,
            Func<GridPoint, GridPoint, float> customStepCost)
        {
            return PlanPath(map, start, goal, isDynamicBlocked, customStepCost, true);
        }

        public PathPlanResult PlanPath(
            GridMap map,
            GridPoint start,
            GridPoint goal,
            Func<GridPoint, bool> isDynamicBlocked,
            Func<GridPoint, GridPoint, float> customStepCost,
            bool applyRackProximityPenalty)
        {
            return PlanPath(map, start, goal, isDynamicBlocked, customStepCost, applyRackProximityPenalty, null);
        }

        public PathPlanResult PlanPath(
            GridMap map,
            GridPoint start,
            GridPoint goal,
            Func<GridPoint, bool> isDynamicBlocked,
            Func<GridPoint, GridPoint, float> customStepCost,
            bool applyRackProximityPenalty,
            int? preferredParityY)
        {
            return PlanPath(map, start, goal, isDynamicBlocked, customStepCost, applyRackProximityPenalty, preferredParityY, null);
        }

        public PathPlanResult PlanPath(
            GridMap map,
            GridPoint start,
            GridPoint goal,
            Func<GridPoint, bool> isDynamicBlocked,
            Func<GridPoint, GridPoint, float> customStepCost,
            bool applyRackProximityPenalty,
            int? preferredParityY,
            int? preferredParityX)
        {
            return PlanPath(map, start, goal, isDynamicBlocked, customStepCost, applyRackProximityPenalty, preferredParityY, preferredParityX, false);
        }

        public PathPlanResult PlanPath(
            GridMap map,
            GridPoint start,
            GridPoint goal,
            Func<GridPoint, bool> isDynamicBlocked,
            Func<GridPoint, GridPoint, float> customStepCost,
            bool applyRackProximityPenalty,
            int? preferredParityY,
            int? preferredParityX,
            bool enableDirectionalParityFlow)
        {
            return PlanPath(map, start, goal, isDynamicBlocked, customStepCost, applyRackProximityPenalty, preferredParityY, preferredParityX, enableDirectionalParityFlow, null, null);
        }

        public PathPlanResult PlanPath(
            GridMap map,
            GridPoint start,
            GridPoint goal,
            Func<GridPoint, bool> isDynamicBlocked,
            Func<GridPoint, GridPoint, float> customStepCost,
            bool applyRackProximityPenalty,
            int? preferredParityY,
            int? preferredParityX,
            bool enableDirectionalParityFlow,
            int[] laneRowLoads,
            int[] laneColLoads)
        {
            if (map == null) throw new ArgumentNullException(nameof(map));

            // 1. 起终点校验
            if (!map.IsInside(start))
                return PathPlanResult.Fail($"起点 {start} 超出地图边界");
            if (!map.IsInside(goal))
                return PathPlanResult.Fail($"终点 {goal} 超出地图边界");
            if (map.IsObstacle(start))
                return PathPlanResult.Fail($"起点 {start} 位于障碍物内");
            if (map.IsObstacle(goal))
                return PathPlanResult.Fail($"终点 {goal} 位于障碍物内");

            if (isDynamicBlocked != null && isDynamicBlocked(goal))
                return PathPlanResult.Fail($"终点 {goal} 当前被动态占用不可通行");

            if (start == goal)
            {
                return PathPlanResult.Ok(new List<GridPoint> { start }, 0f);
            }

            var openSet = new PriorityQueue<(GridPoint Pt, int Dir), float>();
            var cameFrom = new Dictionary<(GridPoint Pt, int Dir), (GridPoint Pt, int Dir)>();
            var costSoFar = new Dictionary<(GridPoint Pt, int Dir), float>();
            var closedSet = new HashSet<(GridPoint Pt, int Dir)>();

            var startState = (Pt: start, Dir: -1);
            costSoFar[startState] = 0f;
            float initialH = ComputeHeuristic(start, null, goal);
            openSet.Enqueue(startState, initialH);

            (GridPoint Pt, int Dir)? goalState = null;

            while (openSet.Count > 0)
            {
                var current = openSet.Dequeue();

                if (current.Pt == goal)
                {
                    goalState = current;
                    break;
                }

                if (!closedSet.Add(current))
                    continue;

                float currentG = costSoFar[current];

                for (int d = 0; d < Directions.Length; d++)
                {
                    GridPoint dir = Directions[d];
                    GridPoint neighbor = current.Pt + dir;

                    if (!map.IsInside(neighbor) || map.IsObstacle(neighbor))
                        continue;

                    // 若设置了动态阻挡检测，且不是目标点，检查是否被阻挡
                    if (isDynamicBlocked != null && neighbor != goal && isDynamicBlocked(neighbor))
                        continue;

                    var nextState = (Pt: neighbor, Dir: d);
                    if (closedSet.Contains(nextState))
                        continue;

                    float stepCost = ComputeStepCost(current, d);
                    if (customStepCost != null)
                    {
                        stepCost += customStepCost(current.Pt, neighbor);
                    }
                    if (applyRackProximityPenalty && map != null)
                    {
                        stepCost += map.GetRackProximityCost(neighbor, goal);
                    }
                    if (map != null)
                    {
                        stepCost += map.GetPickCorridorPenalty(neighbor, start, goal);
                    }

                    // 基于动作方向刚性防逆行 + 目标矢量宏观变道引力的自适应奇偶车道分流机制 (等待区受控排队港湾内部绝对免检，距离终点 <= 1 格豁免)
                    bool isInWaitingZone = map != null && (map.IsWaitingStation(neighbor) || map.IsWaitingStation(current.Pt));
                    if (enableDirectionalParityFlow && !isInWaitingZone && neighbor != goal && neighbor.ManhattanDistance(goal) > 1)
                    {
                        int actionDx = neighbor.X - current.Pt.X;
                        int actionDy = neighbor.Y - current.Pt.Y;
                        int totalDx = goal.X - current.Pt.X;
                        int totalDy = goal.Y - current.Pt.Y;

                        // 1. 微观动作方向刚性防逆行 (绝对消灭在错误车道对向行驶，违规重罚 +8.0)
                        if (actionDx > 0 && Math.Abs(neighbor.Y % 2) != 0) stepCost += 8.0f; // 东行严禁走奇数行
                        else if (actionDx < 0 && Math.Abs(neighbor.Y % 2) != 1) stepCost += 8.0f; // 西行严禁走偶数行
                        else if (actionDy > 0 && Math.Abs(neighbor.X % 2) != 0) stepCost += 8.0f; // 南下严禁走奇数列
                        else if (actionDy < 0 && Math.Abs(neighbor.X % 2) != 1) stepCost += 8.0f; // 北上严禁走偶数列

                        // 2. 宏观目标变道归位引力 (促使非合规车道小车尽快做正交横切，尽早汇入合法巡航车道)
                        if (totalDx >= 2 && Math.Abs(current.Pt.Y % 2) != 0 && actionDy != 0 && Math.Abs(neighbor.Y % 2) == 0)
                        {
                            stepCost -= 0.3f;
                        }
                        else if (totalDx <= -2 && Math.Abs(current.Pt.Y % 2) != 1 && actionDy != 0 && Math.Abs(neighbor.Y % 2) == 1)
                        {
                            stepCost -= 0.3f;
                        }
                        else if (totalDy >= 2 && Math.Abs(current.Pt.X % 2) != 0 && actionDx != 0 && Math.Abs(neighbor.X % 2) == 0)
                        {
                            stepCost -= 0.3f;
                        }
                        else if (totalDy <= -2 && Math.Abs(current.Pt.X % 2) != 1 && actionDx != 0 && Math.Abs(neighbor.X % 2) == 1)
                        {
                            stepCost -= 0.3f;
                        }
                    }

                    // 兼容显式指定的目标车道偏好 (若显式指定，赋予最高优先级的定制偏好)
                    if (preferredParityY.HasValue && neighbor != goal && neighbor.ManhattanDistance(goal) > 1)
                    {
                        if (Math.Abs(neighbor.Y % 2) != preferredParityY.Value)
                        {
                            stepCost += 0.50f;
                        }
                    }

                    if (preferredParityX.HasValue && neighbor != goal && neighbor.ManhattanDistance(goal) > 1)
                    {
                        if (Math.Abs(neighbor.X % 2) != preferredParityX.Value)
                        {
                            stepCost += 0.50f;
                        }
                    }

                    // 3. 动态车道负荷阻抗 (同向多车道平滑分流：当某行/列车多时自动导流至空闲合规平行车道，终点临近 <= 3 格平滑豁免)
                    if (neighbor != goal && neighbor.ManhattanDistance(goal) > 3)
                    {
                        int aDx = neighbor.X - current.Pt.X;
                        int aDy = neighbor.Y - current.Pt.Y;
                        if (aDx != 0 && laneRowLoads != null && neighbor.Y >= 0 && neighbor.Y < laneRowLoads.Length)
                        {
                            int rLoad = laneRowLoads[neighbor.Y];
                            if (rLoad > 0) stepCost += Math.Min(4.0f, rLoad * 1.0f);
                        }
                        if (aDy != 0 && laneColLoads != null && neighbor.X >= 0 && neighbor.X < laneColLoads.Length)
                        {
                            int cLoad = laneColLoads[neighbor.X];
                            if (cLoad > 0) stepCost += Math.Min(4.0f, cLoad * 1.0f);
                        }
                    }

                    float newG = currentG + stepCost;

                    if (!costSoFar.TryGetValue(nextState, out float bestG) || newG < bestG)
                    {
                        costSoFar[nextState] = newG;
                        cameFrom[nextState] = current;
                        float h = ComputeHeuristic(neighbor, dir, goal);
                        openSet.Enqueue(nextState, newG + h);
                    }
                }
            }

            if (goalState.HasValue)
            {
                var reconstructed = ReconstructPath(cameFrom, goalState.Value);
                if (ValidatePath(map, reconstructed, out string validationError))
                {
                    return PathPlanResult.Ok(reconstructed, costSoFar[goalState.Value]);
                }
                return PathPlanResult.Fail($"路径校验不通过: {validationError}");
            }

            return PathPlanResult.Fail($"未找到从 {start} 到 {goal} 的可行路径 (目标不可达)");
        }

        private static List<GridPoint> ReconstructPath(
            Dictionary<(GridPoint Pt, int Dir), (GridPoint Pt, int Dir)> cameFrom,
            (GridPoint Pt, int Dir) current)
        {
            var path = new List<GridPoint> { current.Pt };
            while (cameFrom.TryGetValue(current, out var parent))
            {
                if (parent.Dir == -1) // 到达起点
                {
                    path.Add(parent.Pt);
                    break;
                }
                path.Add(parent.Pt);
                current = parent;
            }
            path.Reverse();
            return path;
        }

        protected virtual float ComputeStepCost((GridPoint Pt, int Dir) current, int nextDir)
        {
            // 计算单步移动的实际代价，A* 将转向动作纳入累积代价惩罚。
            // current: 当前节点状态; nextDir: 下一步移动方向索引。
            float turnCost = (current.Dir >= 0 && current.Dir != nextDir) ? 0.7f : 0f;
            return 1.0f + turnCost;
        }

        protected virtual float ComputeHeuristic(GridPoint current, GridPoint? moveDir, GridPoint goal)
        {
            // 计算 A* 启发式代价值 (0.3 曼哈顿距离 + 0.7 转向成本)。
            // current: 当前评估节点; moveDir: 驶入当前节点的方向微元矢量; goal: 目标终点。
            float manhattan = current.ManhattanDistance(goal);
            float turnCost = EstimateTurnCost(current, moveDir, goal);
            return 0.3f * manhattan + 0.7f * turnCost;
        }

        private static float EstimateTurnCost(GridPoint current, GridPoint? moveDir, GridPoint goal)
        {
            // 估算从当前节点与朝向到达目标所需的最少转向次数。
            if (current == goal) return 0f;
            int dx = goal.X - current.X;
            int dy = goal.Y - current.Y;

            if (!moveDir.HasValue)
            {
                return (dx == 0 || dy == 0) ? 0f : 1f;
            }

            var dir = moveDir.Value;
            if (dy == 0)
            {
                if (dir.Y != 0) return 1f;
                return Math.Sign(dir.X) == Math.Sign(dx) ? 0f : 2f;
            }
            if (dx == 0)
            {
                if (dir.X != 0) return 1f;
                return Math.Sign(dir.Y) == Math.Sign(dy) ? 0f : 2f;
            }

            bool alignsX = dir.X != 0 && Math.Sign(dir.X) == Math.Sign(dx);
            bool alignsY = dir.Y != 0 && Math.Sign(dir.Y) == Math.Sign(dy);
            return (alignsX || alignsY) ? 1f : 2f;
        }

        private static bool ValidatePath(GridMap map, IReadOnlyList<GridPoint> path, out string error)
        {
            error = null;
            if (path == null || path.Count == 0)
            {
                error = "路径为空";
                return false;
            }

            for (int i = 0; i < path.Count; i++)
            {
                if (!map.IsInside(path[i]))
                {
                    error = $"节点 #{i} ({path[i]}) 超出地图边界";
                    return false;
                }
                if (map.IsObstacle(path[i]))
                {
                    error = $"节点 #{i} ({path[i]}) 穿越障碍物";
                    return false;
                }
                if (i > 0)
                {
                    int dist = path[i].ManhattanDistance(path[i - 1]);
                    if (dist != 1)
                    {
                        error = $"节点 #{i - 1} 与节点 #{i} 不连续 (曼哈顿跨度 {dist} != 1)";
                        return false;
                    }
                }
            }
            return true;
        }
    }
}
