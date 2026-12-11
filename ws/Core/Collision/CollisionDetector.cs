using System;
using System.Collections.Generic;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Robots;

namespace WarehouseGridSimulation.Core.Collision
{
    public enum CollisionType
    {
        RobotWithRobot = 0,
        RobotWithObstacle = 1
    }

    /// <summary>
    /// 仿真碰撞事件详情。
    /// 说明：本碰撞检测器属于离散动力学仿真的独立几何包络检测模块，
    /// 独立于调度预约机制，不可作为真实工业现场安全认证避障系统的等价替代。
    /// </summary>
    public class CollisionEvent
    {
        public float SimulationTime { get; }
        public CollisionType Type { get; }
        public int RobotId1 { get; }
        public int? RobotId2 { get; }
        public GridPoint? ObstacleGrid { get; }
        public Pose2D Location { get; }
        public string Description { get; }

        public CollisionEvent(
            float simTime,
            CollisionType type,
            int robotId1,
            int? robotId2,
            GridPoint? obstacleGrid,
            Pose2D location,
            string description)
        {
            SimulationTime = simTime;
            Type = type;
            RobotId1 = robotId1;
            RobotId2 = robotId2;
            ObstacleGrid = obstacleGrid;
            Location = location;
            Description = description;
        }

        public override string ToString() => $"[碰撞告警 @ {SimulationTime:F1}s] {Description}";
    }

    /// <summary>
    /// 独立碰撞检测器。
    /// 独立于交通预约层，基于物理几何尺寸直接评估机器人外包络碰撞风险。
    /// 模型说明：
    /// 1. 采用外包络圆半径近似车体外形 (半径 0.25m)；
    /// 2. 同时检测机器人静态位姿距离与跨越时间步的扫掠 (Swept) 位移，防止高速运动下的穿透 (Tunneling)；
    /// 3. 检测发生碰撞后触发事件，并向仿真引擎报告。
    /// </summary>
    public class CollisionDetector
    {
        private readonly HashSet<string> _activeContactKeys = new HashSet<string>();

        private struct RobotBound
        {
            public int Index;
            public float MinX;
            public float MaxX;
            public float MinY;
            public float MaxY;
        }

        private sealed class BoundsComparer : IComparer<RobotBound>
        {
            public static readonly BoundsComparer Instance = new BoundsComparer();
            public int Compare(RobotBound a, RobotBound b) => a.MinX.CompareTo(b.MinX);
        }

        private RobotBound[] _bounds = new RobotBound[32];

        public int TotalCollisionCount { get; private set; } = 0;

        public List<CollisionEvent> UpdateCollisions(
            float simTime,
            IReadOnlyList<SimulatedRobot> robots,
            GridMap map)
        {
            // 更新当前帧碰撞生命周期状态并返回新发生的碰撞事故列表。
            // simTime: 当前仿真时刻秒数; robots: 活跃机器人实体列表; map: 仓储栅格地图。
            var currentContacts = CheckCollisions(simTime, robots, map);
            var newIncidents = new List<CollisionEvent>();
            var currentKeys = new HashSet<string>();

            foreach (var col in currentContacts)
            {
                string key = GetContactKey(col);
                currentKeys.Add(key);

                if (!_activeContactKeys.Contains(key))
                {
                    TotalCollisionCount++;
                    newIncidents.Add(col);
                }
            }

            _activeContactKeys.Clear();
            foreach (var k in currentKeys)
            {
                _activeContactKeys.Add(k);
            }

            return newIncidents;
        }

        public void Reset()
        {
            // 重置碰撞检测器的累计计数与接触激活状态。
            _activeContactKeys.Clear();
            TotalCollisionCount = 0;
        }

        private static string GetContactKey(CollisionEvent col)
        {
            // 生成碰撞事件的标准化无序接触唯一识别键。
            // col: 目标碰撞事件对象。
            if (col.Type == CollisionType.RobotWithRobot && col.RobotId2.HasValue)
            {
                int minId = Math.Min(col.RobotId1, col.RobotId2.Value);
                int maxId = Math.Max(col.RobotId1, col.RobotId2.Value);
                return $"R:{minId}-{maxId}";
            }
            if (col.Type == CollisionType.RobotWithObstacle && col.ObstacleGrid.HasValue)
            {
                return $"O:{col.RobotId1}-({col.ObstacleGrid.Value.X},{col.ObstacleGrid.Value.Y})";
            }
            return $"U:{col.RobotId1}-{col.Description}";
        }

        public List<CollisionEvent> CheckCollisions(
            float simTime,
            IReadOnlyList<SimulatedRobot> robots,
            GridMap map)
        {
            // 基于物理几何包络与扫掠位移执行静态及跨步长碰撞检测。
            var collisionList = new List<CollisionEvent>();
            if (robots == null || robots.Count == 0) return collisionList;

            float cellSize = map?.CellSizeMeters ?? 0.55f;

            // 1. 机器人与障碍物碰撞检测
            if (map != null)
            {
                foreach (var robot in robots)
                {
                    float r = robot.Config.CollisionRadius;
                    float rx = robot.Position.X;
                    float ry = robot.Position.Y;

                    // 快速筛选机器人周围相交的栅格
                    int minGx = Math.Max(0, (int)Math.Floor((rx - r) / cellSize));
                    int maxGx = Math.Min(map.Width - 1, (int)Math.Floor((rx + r) / cellSize));
                    int minGy = Math.Max(0, (int)Math.Floor((ry - r) / cellSize));
                    int maxGy = Math.Min(map.Height - 1, (int)Math.Floor((ry + r) / cellSize));

                    for (int gx = minGx; gx <= maxGx; gx++)
                    {
                        for (int gy = minGy; gy <= maxGy; gy++)
                        {
                            var gp = new GridPoint(gx, gy);
                            if (map.IsObstacle(gp))
                            {
                                // 圆形与 AABB 矩形碰撞检测
                                float left = gx * cellSize;
                                float right = (gx + 1) * cellSize;
                                float top = gy * cellSize;
                                float bottom = (gy + 1) * cellSize;

                                float closestX = Math.Clamp(rx, left, right);
                                float closestY = Math.Clamp(ry, top, bottom);

                                float dx = rx - closestX;
                                float dy = ry - closestY;
                                float distSq = dx * dx + dy * dy;

                                if (distSq < r * r)
                                {
                                    collisionList.Add(new CollisionEvent(
                                        simTime,
                                        CollisionType.RobotWithObstacle,
                                        robot.Id,
                                        null,
                                        gp,
                                        robot.Position,
                                        $"机器人 #{robot.Id} 与障碍物 {gp} 发生实体干涉碰撞 (距离 {Math.Sqrt(distSq):F3}m < 包络半径 {r:F3}m)"));
                                }
                            }
                        }
                    }
                }
            }

            // 2. 机器人与机器人碰撞检测 (基于一维轴向剪枝 Sweep-and-Prune 与平方距离粗筛加速)
            int robotCount = robots.Count;
            if (robotCount > 1)
            {
                if (_bounds.Length < robotCount)
                {
                    Array.Resize(ref _bounds, Math.Max(robotCount * 2, 32));
                }

                for (int i = 0; i < robotCount; i++)
                {
                    var r = robots[i];
                    float radius = r.Config.CollisionRadius;
                    float px = r.Position.X;
                    float py = r.Position.Y;
                    float ppx = r.PreviousPosition.X;
                    float ppy = r.PreviousPosition.Y;

                    _bounds[i] = new RobotBound
                    {
                        Index = i,
                        MinX = Math.Min(px, ppx) - radius,
                        MaxX = Math.Max(px, ppx) + radius,
                        MinY = Math.Min(py, ppy) - radius,
                        MaxY = Math.Max(py, ppy) + radius
                    };
                }

                Array.Sort(_bounds, 0, robotCount, BoundsComparer.Instance);

                for (int i = 0; i < robotCount; i++)
                {
                    int idx1 = _bounds[i].Index;
                    float maxX1 = _bounds[i].MaxX;
                    float minY1 = _bounds[i].MinY;
                    float maxY1 = _bounds[i].MaxY;

                    for (int j = i + 1; j < robotCount; j++)
                    {
                        if (_bounds[j].MinX > maxX1)
                        {
                            break;
                        }

                        if (_bounds[j].MinY > maxY1 || _bounds[j].MaxY < minY1)
                        {
                            continue;
                        }

                        int idx2 = _bounds[j].Index;
                        int firstIdx = Math.Min(idx1, idx2);
                        int secondIdx = Math.Max(idx1, idx2);
                        var r1 = robots[firstIdx];
                        var r2 = robots[secondIdx];

                        float combinedRadius = r1.Config.CollisionRadius + r2.Config.CollisionRadius;
                        float combinedRadiusSq = combinedRadius * combinedRadius;

                        float dx = r1.Position.X - r2.Position.X;
                        float dy = r1.Position.Y - r2.Position.Y;
                        float distSq = dx * dx + dy * dy;

                        if (distSq < combinedRadiusSq)
                        {
                            float currentDist = (float)Math.Sqrt(distSq);
                            collisionList.Add(new CollisionEvent(
                                simTime,
                                CollisionType.RobotWithRobot,
                                r1.Id,
                                r2.Id,
                                null,
                                r1.Position,
                                $"机器人 #{r1.Id}[({r1.Position.X:F2}m,{r1.Position.Y:F2}m) @ {r1.ConfirmedGrid}] 与 机器人 #{r2.Id}[({r2.Position.X:F2}m,{r2.Position.Y:F2}m) @ {r2.ConfirmedGrid}] 发生车身碰撞 (中心距 {currentDist:F3}m < 安全阈值 {combinedRadius:F3}m)"));
                        }
                        else
                        {
                            // 扫掠碰撞检测：检查前一帧与当前帧两车线段间的最短距离，防止一步跨越穿越碰撞
                            float prevDx = r1.PreviousPosition.X - r2.PreviousPosition.X;
                            float prevDy = r1.PreviousPosition.Y - r2.PreviousPosition.Y;
                            float prevDistSq = prevDx * prevDx + prevDy * prevDy;

                            // 当两车相对高速移动且中途可能交错
                            if (prevDistSq > combinedRadiusSq && distSq > combinedRadiusSq)
                            {
                                // 计算两车在步长中点 (t = 0.5) 时的近似中心距离
                                float midX1 = (r1.PreviousPosition.X + r1.Position.X) * 0.5f;
                                float midY1 = (r1.PreviousPosition.Y + r1.Position.Y) * 0.5f;
                                float midX2 = (r2.PreviousPosition.X + r2.Position.X) * 0.5f;
                                float midY2 = (r2.PreviousPosition.Y + r2.Position.Y) * 0.5f;

                                float dxMid = midX1 - midX2;
                                float dyMid = midY1 - midY2;
                                float midDistSq = dxMid * dxMid + dyMid * dyMid;

                                if (midDistSq < combinedRadiusSq)
                                {
                                    float midDist = (float)Math.Sqrt(midDistSq);
                                    collisionList.Add(new CollisionEvent(
                                        simTime,
                                        CollisionType.RobotWithRobot,
                                        r1.Id,
                                        r2.Id,
                                        null,
                                        r1.Position,
                                        $"机器人 #{r1.Id}[({r1.Position.X:F2}m,{r1.Position.Y:F2}m) @ {r1.ConfirmedGrid}] 与 机器人 #{r2.Id}[({r2.Position.X:F2}m,{r2.Position.Y:F2}m) @ {r2.ConfirmedGrid}] 在步长内发生扫掠交错碰撞 (中点距 {midDist:F3}m < 安全阈值 {combinedRadius:F3}m)"));
                                }
                            }
                        }
                    }
                }
            }

            return collisionList;
        }
    }
}
