using System;
using System.Collections.Generic;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;

namespace WarehouseGridSimulation.Core.Planning
{
    /// <summary>
    /// 统一底层时空 A* 算法规划器 (Space-Time Interval A*)。
    /// 将无厚度的离散时刻扩展为保守的连续占用时间区间 [t_entry, t_exit + buffer]，
    /// 统一为 CBS、ECBS、CA*、WHCA* 提供无冗余的底层时空 A* 搜索核心。
    /// </summary>
    public static class SpaceTimeAStar
    {
        public const int MaxTimeSteps = 160;
        public const double TurnPenaltyCost = 2.5;

        // 默认动力学物理步长换算常数 (米/秒)
        public const double DefaultSpeed = 1.5;
        public const double DefaultCellSize = 0.55;
        public const double StepPhysicalDuration = DefaultCellSize / DefaultSpeed; // 约 0.367 秒/格
        public const double TurnPhysicalDuration = 0.50;                          // 原地旋转约 0.50 秒
        public const double ConservativeBuffer = 0.25;                           // 保守安全时间裕量 0.25 秒

        private static readonly (int X, int Y)[] DirectionsWithWait = new (int, int)[]
        {
            (0, 0),   // 原地等待
            (0, -1),  // 上
            (1, 0),   // 右
            (0, 1),   // 下
            (-1, 0)   // 左
        };

        public static (List<GridPoint> Path, List<TimedPathPoint> TimedPath) SearchPath(
            GridMap map,
            GridPoint start,
            GridPoint target,
            int agentId,
            Func<int, GridPoint, GridPoint, double, double, bool> isIntervalConflict,
            int maxSteps = MaxTimeSteps,
            double suboptimality = 1.0,
            Func<GridPoint, bool> isDynamicBlocked = null,
            bool applyRackProximityPenalty = true,
            int? preferredParityY = null,
            int? preferredParityX = null,
            bool enableDirectionalParityFlow = false,
            int[] laneRowLoads = null,
            int[] laneColLoads = null)
        {
            // 执行带保守连续时间区间检验与动态障碍过滤的时空 A* 搜索。
            // map: 仓储栅格地图; start: 规划起点网格; target: 规划终点网格; agentId: 智能体全局编号; isIntervalConflict: 时空碰撞冲突校验委托; maxSteps: 最大时间步长上限; suboptimality: 次优启发式松弛因子; isDynamicBlocked: 动态障碍物过滤委托; applyRackProximityPenalty: 是否施加靠近货架通道的静态地形成本惩罚; preferredParityY: 可选的目标车道行数奇偶偏好; preferredParityX: 可选的目标车道列数奇偶偏好; enableDirectionalParityFlow: 是否启用基于瞬时移动动向矢量的车道奇偶分流机制; laneRowLoads: 可选的全场各行小车负荷密度快照; laneColLoads: 可选的全场各列小车负荷密度快照。
            if (start == target)
            {
                var p = new List<GridPoint> { start };
                var tp = new List<TimedPathPoint> { new TimedPathPoint(start, 0.0, 1000.0) };
                return (p, tp);
            }

            int gridCols = map?.Width ?? 30;
            int gridRows = map?.Height ?? 30;

            var openSet = new PriorityQueue<STNode, double>();
            var bestCostAtState = new Dictionary<int, double>();

            double initialH = CalculateHeuristic(start, target, (0, 0), suboptimality);
            var startNode = new STNode(start.X, start.Y, 0, 0.0, (0, 0), 0.0, initialH);
            openSet.Enqueue(startNode, startNode.FCost);
            bestCostAtState[GetStateKey(start.X, start.Y, 0)] = 0.0;

            STNode bestGoalNode = null;

            while (openSet.Count > 0)
            {
                var current = openSet.Dequeue();

                // 达到目标网格判定
                if (current.X == target.X && current.Y == target.Y)
                {
                    bool tailClear = true;
                    double goalLeaveTime = current.PhysTime + 1000.0; // 到达终点后持续保守锁定
                    if (isIntervalConflict != null && isIntervalConflict(agentId, target, target, current.PhysTime, goalLeaveTime))
                    {
                        tailClear = false;
                    }

                    if (tailClear)
                    {
                        bestGoalNode = current;
                        break;
                    }
                }

                if (current.Time >= maxSteps)
                {
                    continue;
                }

                int nextStep = current.Time + 1;
                var currPt = new GridPoint(current.X, current.Y);

                for (int d = 0; d < DirectionsWithWait.Length; d++)
                {
                    int nx = current.X + DirectionsWithWait[d].X;
                    int ny = current.Y + DirectionsWithWait[d].Y;

                    if (nx < 0 || nx >= gridCols || ny < 0 || ny >= gridRows)
                    {
                        continue;
                    }

                    var nextPt = new GridPoint(nx, ny);
                    if (map != null && map.IsObstacle(nextPt))
                    {
                        continue;
                    }

                    if (isDynamicBlocked != null && isDynamicBlocked(nextPt))
                    {
                        continue;
                    }

                    // 严禁 180° 倒车掉头摆动：动作不得退回刚离开的父节点网格，避让必须通过原地等待或侧向绕行实现
                    if (current.Parent != null && d != 0 && nx == current.Parent.X && ny == current.Parent.Y)
                    {
                        continue;
                    }

                    (int X, int Y) outDir = DirectionsWithWait[d];

                    // 计算该动作需要的物理耗时区间 (考虑转弯与直行)
                    double actionDuration;
                    double stepCost;

                    if (d == 0)
                    {
                        // 原地等待避让让行
                        actionDuration = StepPhysicalDuration;
                        stepCost = 1.05;
                    }
                    else
                    {
                        actionDuration = StepPhysicalDuration;
                        stepCost = 1.0;

                        // 转向惩罚判定：若与上一动作方向改变，计入转向耗时与转向代价
                        if (current.InDir != (0, 0) && current.InDir != outDir)
                        {
                            actionDuration += TurnPhysicalDuration;
                            stepCost += TurnPenaltyCost;
                        }

                        // 增加靠近货架障碍物通道的静态地形成本惩罚，引导小车常态走开阔外侧车道 (由任务意图决定是否启用)
                        if (applyRackProximityPenalty && map != null)
                        {
                            stepCost += map.GetRackProximityCost(nextPt, target);
                        }

                        // 增加上货口出港通道保护惩罚，严禁无关小车借道穿行门口堵塞发车 (正当出港或进站小车自动豁免)
                        if (map != null)
                        {
                            stepCost += map.GetPickCorridorPenalty(nextPt, start, target);
                        }

                        // 基于动作方向刚性防逆行 + 目标矢量宏观变道引力的自适应奇偶车道分流机制 (等待区受控排队港湾内部绝对免检，距离终点 <= 1 格豁免)
                        bool isInWaitingZone = map != null && (map.IsWaitingStation(nextPt) || map.IsWaitingStation(currPt));
                        if (enableDirectionalParityFlow && !isInWaitingZone && d > 0 && nextPt != target && nextPt.ManhattanDistance(target) > 1)
                        {
                            int actionDx = outDir.X;
                            int actionDy = outDir.Y;
                            int totalDx = target.X - current.X;
                            int totalDy = target.Y - current.Y;

                            // 1. 微观动作方向刚性防逆行 (绝对消灭在错误车道对向行驶，违规重罚 +8.0)
                            if (actionDx > 0 && Math.Abs(ny % 2) != 0) stepCost += 8.0; // 东行严禁走奇数行
                            else if (actionDx < 0 && Math.Abs(ny % 2) != 1) stepCost += 8.0; // 西行严禁走偶数行
                            else if (actionDy > 0 && Math.Abs(nx % 2) != 0) stepCost += 8.0; // 南下严禁走奇数列
                            else if (actionDy < 0 && Math.Abs(nx % 2) != 1) stepCost += 8.0; // 北上严禁走偶数列

                            // 2. 宏观目标变道归位引力 (促使非合规车道小车尽快做正交横切，尽早汇入合法巡航车道)
                            if (totalDx >= 2 && Math.Abs(current.Y % 2) != 0 && actionDy != 0 && Math.Abs(ny % 2) == 0)
                            {
                                stepCost -= 0.3;
                            }
                            else if (totalDx <= -2 && Math.Abs(current.Y % 2) != 1 && actionDy != 0 && Math.Abs(ny % 2) == 1)
                            {
                                stepCost -= 0.3;
                            }
                            else if (totalDy >= 2 && Math.Abs(current.X % 2) != 0 && actionDx != 0 && Math.Abs(nx % 2) == 0)
                            {
                                stepCost -= 0.3;
                            }
                            else if (totalDy <= -2 && Math.Abs(current.X % 2) != 1 && actionDx != 0 && Math.Abs(nx % 2) == 1)
                            {
                                stepCost -= 0.3;
                            }
                        }

                        // 兼容显式指定的目标车道偏好 (若显式指定，赋予最高优先级的定制偏好)
                        if (preferredParityY.HasValue && nextPt != target && nextPt.ManhattanDistance(target) > 1)
                        {
                            if (Math.Abs(nextPt.Y % 2) != preferredParityY.Value)
                            {
                                stepCost += 0.50;
                            }
                        }

                        if (preferredParityX.HasValue && nextPt != target && nextPt.ManhattanDistance(target) > 1)
                        {
                            if (Math.Abs(nextPt.X % 2) != preferredParityX.Value)
                            {
                                stepCost += 0.50;
                            }
                        }

                        // 3. 动态车道负荷阻抗 (同向多车道平滑分流：当某行/列车多时自动导流至空闲合规平行车道，终点临近 <= 3 格平滑豁免)
                        if (d > 0 && nextPt != target && nextPt.ManhattanDistance(target) > 3)
                        {
                            if (outDir.X != 0 && laneRowLoads != null && ny >= 0 && ny < laneRowLoads.Length)
                            {
                                int rLoad = laneRowLoads[ny];
                                if (rLoad > 0) stepCost += Math.Min(4.0, rLoad * 1.0);
                            }
                            if (outDir.Y != 0 && laneColLoads != null && nx >= 0 && nx < laneColLoads.Length)
                            {
                                int cLoad = laneColLoads[nx];
                                if (cLoad > 0) stepCost += Math.Min(4.0, cLoad * 1.0);
                            }
                        }
                    }

                    double enterTime = current.PhysTime;
                    double leaveTime = enterTime + actionDuration + ConservativeBuffer;

                    // 核心校验：区间冲突判定 [enterTime, leaveTime] 是否与其它智能体的时间预约重叠
                    if (isIntervalConflict != null && isIntervalConflict(agentId, currPt, nextPt, enterTime, leaveTime))
                    {
                        continue;
                    }

                    double newG = current.GCost + stepCost;
                    int stateKey = GetStateKey(nx, ny, nextStep);

                    if (bestCostAtState.TryGetValue(stateKey, out double existingG) && newG >= existingG)
                    {
                        continue;
                    }

                    bestCostAtState[stateKey] = newG;
                    var nextInDir = (d == 0) ? current.InDir : outDir;
                    double nextPhysTime = current.PhysTime + actionDuration;
                    double h = CalculateHeuristic(nextPt, target, nextInDir, suboptimality);

                    var nextNode = new STNode(nx, ny, nextStep, nextPhysTime, nextInDir, newG, h, current);
                    openSet.Enqueue(nextNode, nextNode.FCost);
                }
            }

            if (bestGoalNode == null)
            {
                return (null, null);
            }

            // 回溯重构路径与时间预约序列
            var path = new List<GridPoint>();
            var timedPath = new List<TimedPathPoint>();
            var currNode = bestGoalNode;

            bool isGoal = true;
            while (currNode != null)
            {
                var pt = new GridPoint(currNode.X, currNode.Y);
                path.Add(pt);
                double exitTime = isGoal
                    ? (currNode.PhysTime + 1000.0)
                    : (currNode.PhysTime + StepPhysicalDuration + ConservativeBuffer);
                timedPath.Add(new TimedPathPoint(pt, currNode.PhysTime, exitTime));
                isGoal = false;
                currNode = currNode.Parent;
            }

            path.Reverse();
            timedPath.Reverse();
            return (path, timedPath);
        }

        private static double CalculateHeuristic(GridPoint current, GridPoint target, (int X, int Y) currentDir, double suboptimality)
        {
            // 计算带有航向转向惩罚预估的时空启发式曼哈顿距离。
            // current: 当前网格坐标; currentDir: 驶入方向向量。
            int dx = Math.Abs(current.X - target.X);
            int dy = Math.Abs(current.Y - target.Y);
            double manhattan = (dx + dy) * 1.0005;

            double turnPred = 0.0;
            if (dx > 0 && dy > 0)
            {
                turnPred += 1.0;
            }

            if (currentDir != (0, 0))
            {
                bool alignX = (currentDir.X != 0 && (target.X - current.X) * currentDir.X > 0);
                bool alignY = (currentDir.Y != 0 && (target.Y - current.Y) * currentDir.Y > 0);
                if (!alignX && !alignY)
                {
                    turnPred += 1.0;
                }
            }

            return (manhattan + turnPred * TurnPenaltyCost) * suboptimality;
        }

        private static int GetStateKey(int x, int y, int time)
        {
            // 将网格坐标与离散时间步编码为紧凑唯一的哈希键。
            return (time << 16) | ((x & 0xFF) << 8) | (y & 0xFF);
        }

        private sealed class STNode
        {
            public int X;
            public int Y;
            public int Time;
            public double PhysTime;
            public (int X, int Y) InDir;
            public double GCost;
            public double HCost;
            public double FCost => GCost + HCost;
            public STNode Parent;

            public STNode(int x, int y, int time, double physTime, (int X, int Y) inDir, double g, double h, STNode parent = null)
            {
                X = x;
                Y = y;
                Time = time;
                PhysTime = physTime;
                InDir = inDir;
                GCost = g;
                HCost = h;
                Parent = parent;
            }
        }
    }
}
