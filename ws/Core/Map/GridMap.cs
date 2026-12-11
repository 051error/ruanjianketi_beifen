using System;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Core.Geometry;

namespace WarehouseGridSimulation.Core.Map
{
    /// <summary>
    /// 二维栅格仓储地图模型。
    /// 坐标系说明：
    /// - 栅格坐标：X 为列索引 [0, Width - 1] (从左向右递增)；Y 为行索引 [0, Height - 1] (从上到下递增)。
    /// - 物理世界坐标：单位为米 (m)。每个栅格对应宽度和高度均为 CellSizeMeters 的正方形。
    /// - 栅格 (X, Y) 的物理中心为：((X + 0.5) * CellSizeMeters, (Y + 0.5) * CellSizeMeters)。
    /// </summary>
    public class GridMap
    {
        public string Name { get; set; } = "WarehouseMap";
        public int Width { get; }
        public int Height { get; }
        public float CellSizeMeters { get; }

        private readonly HashSet<GridPoint> _obstacles;
        private readonly Dictionary<int, Station> _stations;
        public const float DefaultRackProximityPenalty = 1.2f;
        public const float DefaultPickCorridorPenalty = 15.0f;
        private bool _rackProximityDirty = true;
        private bool _pickCorridorDirty = true;
        private readonly HashSet<GridPoint> _rackAdjacentGrids = new();
        private readonly Dictionary<GridPoint, GridPoint> _pickCorridorByGrid = new();
        private readonly HashSet<GridPoint> _waitingStationGrids = new();

        public IReadOnlyCollection<GridPoint> Obstacles => _obstacles;
        public IReadOnlyCollection<Station> Stations => _stations.Values;

        public IEnumerable<Station> PickStations => _stations.Values.Where(s => s.Type == StationType.Pick);
        public IEnumerable<Station> DropStations => _stations.Values.Where(s => s.Type == StationType.Drop);
        public IEnumerable<Station> WaitingStations => _stations.Values.Where(s => s.Type == StationType.Waiting);

        public bool IsWaitingStation(GridPoint point)
        {
            return _waitingStationGrids.Contains(point);
        }

        public GridMap(int width, int height, float cellSizeMeters = 0.55f)
        {
            if (width <= 0) throw new ArgumentOutOfRangeException(nameof(width), "地图宽度必须大于 0");
            if (height <= 0) throw new ArgumentOutOfRangeException(nameof(height), "地图高度必须大于 0");
            if (cellSizeMeters <= 0f) throw new ArgumentOutOfRangeException(nameof(cellSizeMeters), "网格边长必须大于 0");

            Width = width;
            Height = height;
            CellSizeMeters = cellSizeMeters;
            _obstacles = new HashSet<GridPoint>();
            _stations = new Dictionary<int, Station>();
        }

        public bool IsInside(GridPoint point)
        {
            return point.X >= 0 && point.X < Width && point.Y >= 0 && point.Y < Height;
        }

        public bool IsObstacle(GridPoint point)
        {
            return _obstacles.Contains(point);
        }

        public bool IsWalkable(GridPoint point)
        {
            return IsInside(point) && !IsObstacle(point);
        }

        public void SetObstacle(GridPoint point, bool isObstacle)
        {
            if (!IsInside(point)) return;
            bool changed = isObstacle ? _obstacles.Add(point) : _obstacles.Remove(point);
            if (changed)
            {
                _rackProximityDirty = true;
                _pickCorridorDirty = true;
            }
        }

        /// <summary>
        /// 获取当前栅格是否与货架障碍物实体正交相邻 (上下左右 1 格邻域)。
        /// </summary>
        public bool IsNearObstacle(GridPoint point)
        {
            EnsureRackProximityCache();
            return _rackAdjacentGrids.Contains(point);
        }

        /// <summary>
        /// 获取栅格靠近货架障碍物的通道通行附加代价。
        /// 规则：
        /// - 与货架障碍物相邻的可通行通道栅格赋予 DefaultRackProximityPenalty 惩罚；
        /// - 终点临近豁免：若目标栅格本身临近货架，小车在最后临近目标 (ManhattanDistance <= 1) 时豁免惩罚，确保能顺畅进出作业工位。
        /// </summary>
        public float GetRackProximityCost(GridPoint point, GridPoint goal)
        {
            if (point == goal) return 0f;
            EnsureRackProximityCache();
            if (!_rackAdjacentGrids.Contains(point)) return 0f;

            // 终点临近豁免：进入目标周围 1 格以内时免除惩罚
            if (point.ManhattanDistance(goal) <= 1) return 0f;

            return DefaultRackProximityPenalty;
        }

        private void EnsureRackProximityCache()
        {
            if (!_rackProximityDirty) return;
            _rackAdjacentGrids.Clear();
            var dirs = new (int X, int Y)[] { (0, 1), (0, -1), (1, 0), (-1, 0) };
            foreach (var obs in _obstacles)
            {
                foreach (var (dx, dy) in dirs)
                {
                    var p = new GridPoint(obs.X + dx, obs.Y + dy);
                    if (IsInside(p) && !_obstacles.Contains(p))
                    {
                        _rackAdjacentGrids.Add(p);
                    }
                }
            }
            _rackProximityDirty = false;
        }

        /// <summary>
        /// 获取小车路径经过上货口及其关键出站咽喉通道时的保护通行惩罚。
        /// </summary>
        public float GetPickCorridorPenalty(GridPoint point, GridPoint start, GridPoint goal)
        {
            // 获取小车借道穿行上货口出站通道的惩罚代价并在正当作业时精准豁免。
            // point: 当前待评估通行的目标栅格; start: 规划任务起点栅格; goal: 规划任务终点栅格。
            if (point == goal || point == start) return 0f;
            EnsurePickCorridorCache();
            if (!_pickCorridorByGrid.TryGetValue(point, out var pickPos)) return 0f;

            // 双向豁免：起点属于该上货口区域 (出港发车) 或终点属于该上货口区域 (进港接单) 免收惩罚
            if (start == pickPos || start.ManhattanDistance(pickPos) <= 1) return 0f;
            if (goal == pickPos || goal.ManhattanDistance(pickPos) <= 1) return 0f;

            return DefaultPickCorridorPenalty;
        }

        private void EnsurePickCorridorCache()
        {
            if (!_pickCorridorDirty) return;
            _pickCorridorByGrid.Clear();
            var waitingPosSet = new HashSet<GridPoint>(WaitingStations.Select(s => s.Position));
            var dirs = new (int X, int Y)[] { (0, 1), (0, -1), (1, 0), (-1, 0) };

            foreach (var pick in PickStations)
            {
                // 1. 上货工位自身纳入保护
                _pickCorridorByGrid[pick.Position] = pick.Position;

                // 2. 上货工位直通主干道的可通行咽喉出站网格纳入保护
                foreach (var (dx, dy) in dirs)
                {
                    var exitPt = new GridPoint(pick.Position.X + dx, pick.Position.Y + dy);
                    if (IsWalkable(exitPt) && !waitingPosSet.Contains(exitPt))
                    {
                        _pickCorridorByGrid[exitPt] = pick.Position;
                    }
                }
            }
            _pickCorridorDirty = false;
        }

        public void AddStation(Station station)
        {
            if (station == null) throw new ArgumentNullException(nameof(station));
            _stations[station.Id] = station;
            if (station.Type == StationType.Waiting)
            {
                _waitingStationGrids.Add(station.Position);
            }
            _pickCorridorDirty = true;
        }

        public Station GetStation(int id)
        {
            _stations.TryGetValue(id, out var station);
            return station;
        }

        /// <summary>
        /// 根据站点名称或数字编号查找仓储站点。
        /// 规则：优先按名称精确匹配（忽略大小写）；若未匹配且输入为数字，按站点 ID 匹配。
        /// </summary>
        public Station FindStation(string nameOrId)
        {
            if (string.IsNullOrWhiteSpace(nameOrId)) return null;
            string trimmed = nameOrId.Trim();

            // 1. 优先按名称匹配
            var byName = _stations.Values.FirstOrDefault(s => string.Equals(s.Name, trimmed, StringComparison.OrdinalIgnoreCase));
            if (byName != null) return byName;

            // 2. 若输入为纯数字，按数字 ID 匹配
            if (int.TryParse(trimmed, out int id) && _stations.TryGetValue(id, out var byId))
            {
                return byId;
            }

            return null;
        }

        public (float X, float Y) GridToWorldCenter(GridPoint point)
        {
            return ((point.X + 0.5f) * CellSizeMeters, (point.Y + 0.5f) * CellSizeMeters);
        }

        public GridPoint WorldToGrid(float x, float y)
        {
            int gx = (int)Math.Floor(x / CellSizeMeters);
            int gy = (int)Math.Floor(y / CellSizeMeters);
            return new GridPoint(gx, gy);
        }
    }
}
