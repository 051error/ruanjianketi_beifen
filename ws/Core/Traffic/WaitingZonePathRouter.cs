using System;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Planning;

namespace WarehouseGridSimulation.Core.Traffic
{
    /// <summary>
    /// 等待区固定路径路由器，在地图导入期预计算所有等待栅格到上货工位的 A* 固定路线并缓存。
    /// </summary>
    public class WaitingZonePathRouter
    {
        private readonly GridMap _map;
        private readonly GridPoint _pickGrid;
        private readonly GridPoint _entryGrid;
        private readonly HashSet<GridPoint> _waitingGrids = new HashSet<GridPoint>();
        private readonly HashSet<GridPoint> _outboundCorridorGrids = new HashSet<GridPoint>();
        private readonly HashSet<GridPoint> _exitGrids = new HashSet<GridPoint>();
        private readonly Dictionary<GridPoint, IReadOnlyList<GridPoint>> _pathsToPick = new Dictionary<GridPoint, IReadOnlyList<GridPoint>>();

        public GridPoint PickGrid => _pickGrid;
        public GridPoint EntryGrid => _entryGrid;
        public IReadOnlyCollection<GridPoint> WaitingGrids => _waitingGrids;
        public IReadOnlyCollection<GridPoint> OutboundCorridorGrids => _outboundCorridorGrids;
        public IReadOnlyCollection<GridPoint> ExitGrids => _exitGrids;

        public WaitingZonePathRouter(GridMap map)
        {
            // 初始化等待区路由器并在地图导入期预计算全部等待格到上货口的固定路径。
            // map: 仓储栅格地图对象。
            _map = map ?? throw new ArgumentNullException(nameof(map));

            var pickStation = map.PickStations.FirstOrDefault();
            if (pickStation == null)
            {
                throw new InvalidOperationException("地图中未配置上货区站点 (StationType.Pick)");
            }
            _pickGrid = pickStation.Position;

            var waitingStations = map.WaitingStations.ToList();
            if (waitingStations.Count == 0)
            {
                throw new InvalidOperationException("地图中未配置任何等待区站点 (StationType.Waiting)");
            }

            foreach (var st in waitingStations)
            {
                _waitingGrids.Add(st.Position);
            }

            // 1. 确定等待区入口：若有明确命名为入口的站点则优先选用，否则自适应选取距离上货口最远端作为入口
            var namedEntry = waitingStations.FirstOrDefault(s => s.Name != null && s.Name.Contains("入口"));
            if (namedEntry != null)
            {
                _entryGrid = namedEntry.Position;
            }
            else
            {
                _entryGrid = waitingStations
                    .OrderByDescending(s => s.Position.ManhattanDistance(_pickGrid))
                    .First().Position;
            }

            // 2. 地图导入期使用 A* 预计算每一个等待格到达上货口的固定路径 (优先保持在等待区通道内流转)
            var astar = new AStarPlanner();
            foreach (var st in waitingStations)
            {
                var result = astar.PlanPath(map, st.Position, _pickGrid, pt => !_waitingGrids.Contains(pt) && pt != _pickGrid);
                if (!result.Success || result.Path == null || result.Path.Count == 0)
                {
                    result = astar.PlanPath(map, st.Position, _pickGrid);
                }

                if (result.Success && result.Path != null && result.Path.Count > 0)
                {
                    _pathsToPick[st.Position] = result.Path;
                }
                else
                {
                    // 若无障碍阻隔，采用保底直达路径
                    _pathsToPick[st.Position] = new List<GridPoint> { st.Position, _pickGrid };
                }
            }

            // 3. 构建出站走廊集合与出站口网格：包含上货口自身及所有直达上货口的出站出口咽喉网格
            _outboundCorridorGrids.Add(_pickGrid);
            foreach (var path in _pathsToPick.Values)
            {
                if (path.Count >= 2)
                {
                    _outboundCorridorGrids.Add(path[^2]);
                    _exitGrids.Add(path[^2]);
                }
            }
        }

        public bool IsInWaitingZone(GridPoint pt)
        {
            // 校验指定栅格是否位于等待区内部。
            // pt: 待判断的二维栅格坐标。
            return _waitingGrids.Contains(pt);
        }

        public bool IsOutboundCorridor(GridPoint pt)
        {
            // 判断指定网格是否属于上货口及其关键出站单向连接走廊。
            // pt: 待判断的网格坐标。
            return _outboundCorridorGrids.Contains(pt);
        }

        public bool IsExitGrid(GridPoint pt)
        {
            // 判断指定网格是否为可直接一步驶入上货工位的出站口咽喉网格。
            // pt: 待判断的网格坐标。
            return _exitGrids.Contains(pt);
        }

        public IReadOnlyList<GridPoint> GetPrecomputedPathToPick(GridPoint from)
        {
            // 获取指定等待栅格直达上货工位的离线预计算固定路径。
            // from: 起始等待栅格。
            if (_pathsToPick.TryGetValue(from, out var path))
            {
                return path;
            }
            return new List<GridPoint> { from, _pickGrid };
        }

        public GridPoint? FindBestAvailableWaitingGrid(IEnumerable<GridPoint> occupiedOrReservedGrids)
        {
            // 寻找等待区中未被占用且距离上货口曼哈顿距离最小的最佳空闲等待格。
            // occupiedOrReservedGrids: 当前已被其他小车物理占有或预约锁定的栅格集合。
            var occupiedSet = occupiedOrReservedGrids != null
                ? new HashSet<GridPoint>(occupiedOrReservedGrids)
                : new HashSet<GridPoint>();

            return _waitingGrids
                .Where(g => !occupiedSet.Contains(g))
                .OrderBy(g => g.ManhattanDistance(_pickGrid))
                .ThenBy(g => g.Y)
                .ThenBy(g => g.X)
                .Cast<GridPoint?>()
                .FirstOrDefault();
        }

        public GridPoint? FindBestWaitingGridForReturn(IEnumerable<GridPoint> occupiedOrReservedGrids)
        {
            // 寻找等待区中未被占用且优先靠近入口端(队尾)的最佳空闲等待格。
            // occupiedOrReservedGrids: 当前已被其他小车物理占有或预约锁定的栅格集合。
            var occupiedSet = occupiedOrReservedGrids != null
                ? new HashSet<GridPoint>(occupiedOrReservedGrids)
                : new HashSet<GridPoint>();

            return _waitingGrids
                .Where(g => !occupiedSet.Contains(g))
                .OrderBy(g => g.ManhattanDistance(_entryGrid))
                .ThenByDescending(g => g.ManhattanDistance(_pickGrid))
                .ThenBy(g => g.Y)
                .ThenBy(g => g.X)
                .Cast<GridPoint?>()
                .FirstOrDefault();
        }
    }
}
