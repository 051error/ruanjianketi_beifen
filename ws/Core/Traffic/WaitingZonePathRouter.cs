using System;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Planning;

namespace WarehouseGridSimulation.Core.Traffic
{
    /// <summary>
    /// 等待区固定路径路由器，在地图导入期预计算所有等待栅格到其绑定上货工位的 A* 固定路线并缓存。
    /// 支持多等待区块与邻接多上货口的拓扑绑定。
    /// </summary>
    public class WaitingZonePathRouter
    {
        private readonly GridMap _map;
        private readonly GridPoint _pickGrid;
        private readonly GridPoint _entryGrid;
        private readonly List<Station> _pickStations;
        private readonly Dictionary<GridPoint, Station> _pickStationByGrid;
        private readonly HashSet<GridPoint> _waitingGrids = new HashSet<GridPoint>();
        private readonly HashSet<GridPoint> _outboundCorridorGrids = new HashSet<GridPoint>();
        private readonly HashSet<GridPoint> _exitGrids = new HashSet<GridPoint>();
        private readonly Dictionary<GridPoint, Station> _exitGridToPickStation = new Dictionary<GridPoint, Station>();
        private readonly Dictionary<GridPoint, IReadOnlyList<GridPoint>> _pathsToPick = new Dictionary<GridPoint, IReadOnlyList<GridPoint>>();
        private readonly List<WaitingZoneBlock> _blocks = new List<WaitingZoneBlock>();
        private readonly Dictionary<GridPoint, WaitingZoneBlock> _blockByGrid = new Dictionary<GridPoint, WaitingZoneBlock>();

        public GridPoint PickGrid => _pickGrid;
        public GridPoint EntryGrid => _entryGrid;
        public IReadOnlyList<Station> PickStations => _pickStations;
        public IReadOnlyCollection<GridPoint> PickGrids => _pickStationByGrid.Keys;
        public IReadOnlyCollection<GridPoint> WaitingGrids => _waitingGrids;
        public IReadOnlyCollection<GridPoint> OutboundCorridorGrids => _outboundCorridorGrids;
        public IReadOnlyCollection<GridPoint> ExitGrids => _exitGrids;
        public IReadOnlyList<WaitingZoneBlock> Blocks => _blocks;

        public WaitingZonePathRouter(GridMap map)
        {
            // 初始化等待区路由器并在地图导入期预计算全部等待格到其绑定上货口的固定路径。
            // map: 仓储栅格地图对象。
            _map = map ?? throw new ArgumentNullException(nameof(map));

            var pickStations = map.PickStations.ToList();
            if (pickStations.Count == 0)
            {
                throw new InvalidOperationException("地图中未配置上货区站点 (StationType.Pick)");
            }
            _pickStations = pickStations;
            _pickStationByGrid = pickStations.ToDictionary(s => s.Position);
            _pickGrid = pickStations[0].Position;

            var waitingStations = map.WaitingStations.ToList();
            if (waitingStations.Count == 0)
            {
                throw new InvalidOperationException("地图中未配置任何等待区站点 (StationType.Waiting)");
            }

            foreach (var st in waitingStations)
            {
                _waitingGrids.Add(st.Position);
            }

            // 1. 基于 4-邻接连续性泛洪切分所有独立的等待区块 (Connected Components) 并绑定邻接上货口
            var unvisited = new HashSet<GridPoint>(_waitingGrids);
            var neighborDirs = new[] { new GridPoint(1, 0), new GridPoint(-1, 0), new GridPoint(0, 1), new GridPoint(0, -1) };
            int blockId = 1;

            while (unvisited.Count > 0)
            {
                var seed = unvisited.First();
                unvisited.Remove(seed);

                var cluster = new List<GridPoint> { seed };
                var queue = new Queue<GridPoint>();
                queue.Enqueue(seed);

                while (queue.Count > 0)
                {
                    var cur = queue.Dequeue();
                    foreach (var d in neighborDirs)
                    {
                        var neighbor = new GridPoint(cur.X + d.X, cur.Y + d.Y);
                        if (unvisited.Contains(neighbor))
                        {
                            unvisited.Remove(neighbor);
                            cluster.Add(neighbor);
                            queue.Enqueue(neighbor);
                        }
                    }
                }

                // 拓扑邻接判定：直接判断等待区块是否与上货工位空间 4-邻接 (曼哈顿距离 == 1)
                // 业务上等待区必须与上货口物理直接邻接才能直接进站上货；若无直接邻接工位则兜底按空间最近匹配
                var adjacentPicks = pickStations
                    .Where(p => cluster.Any(g => g.ManhattanDistance(p.Position) == 1))
                    .OrderBy(p => p.Id)
                    .ToList();

                var boundPick = adjacentPicks.Count > 0
                    ? adjacentPicks.First()
                    : pickStations
                        .OrderBy(p => cluster.Min(g => g.ManhattanDistance(p.Position)))
                        .ThenBy(p => p.Id)
                        .First();

                // 确定区块入口：优先选用区块内命名含“入口”的站点，否则选取区块内距离其绑定上货口最远端
                var namedEntry = map.WaitingStations.FirstOrDefault(s => cluster.Contains(s.Position) && s.Name != null && s.Name.Contains("入口"));
                GridPoint clusterEntry = namedEntry != null
                    ? namedEntry.Position
                    : cluster.OrderByDescending(g => g.ManhattanDistance(boundPick.Position)).First();

                var block = new WaitingZoneBlock(blockId++, cluster, boundPick, clusterEntry);
                _blocks.Add(block);
                foreach (var pt in cluster)
                {
                    _blockByGrid[pt] = block;
                }
            }

            // 确定全局缺省等待区入口（兼容老接口）：优先含“入口”命名站点，否则选用首区块入口
            var overallNamedEntry = waitingStations.FirstOrDefault(s => s.Name != null && s.Name.Contains("入口"));
            _entryGrid = overallNamedEntry != null
                ? overallNamedEntry.Position
                : (_blocks.FirstOrDefault()?.EntryGrid ?? waitingStations.OrderByDescending(s => s.Position.ManhattanDistance(_pickGrid)).First().Position);

            // 2. 地图导入期使用 A* 预计算每一个等待格到达其绑定上货口的固定路径 (注入自适应主轴流向导流模型，彻底消除提前横切单排汇流)
            var astar = new AStarPlanner();
            foreach (var block in _blocks)
            {
                var pickPos = block.PickGrid;
                int minX = block.Grids.Min(g => g.X);
                int maxX = block.Grids.Max(g => g.X);
                int minY = block.Grids.Min(g => g.Y);
                int maxY = block.Grids.Max(g => g.Y);

                int spanX = maxX - minX + 1;
                int spanY = maxY - minY + 1;
                bool isHorizontalQueue = spanX >= spanY;

                // 计算该等待区块最靠近上货工位的最内汇流线 (Inner Merge Line)
                int innerMergeX = (pickPos.X >= maxX) ? maxX : (pickPos.X <= minX ? minX : (Math.Abs(pickPos.X - maxX) <= Math.Abs(pickPos.X - minX) ? maxX : minX));
                int innerMergeY = (pickPos.Y >= maxY) ? maxY : (pickPos.Y <= minY) ? minY : (Math.Abs(pickPos.Y - maxY) <= Math.Abs(pickPos.Y - minY) ? maxY : minY);

                Func<GridPoint, GridPoint, float> waitingZoneFlowCost = (from, to) =>
                {
                    if (!block.GridSet.Contains(from) || !block.GridSet.Contains(to)) return 0f;

                    if (isHorizontalQueue)
                    {
                        // 横向长条等待区 (列数 >= 行数)：车流应在各自排内沿 X 轴向最内列推进；未到达最内列时提前跨排施加高额惩罚
                        if (from.X != innerMergeX && from.Y != to.Y)
                        {
                            return 10.0f;
                        }
                    }
                    else
                    {
                        // 纵向狭长等待区 (行数 > 列数)：车流应在各自列内沿 Y 轴向最内排推进；未到达最内排时提前跨列施加高额惩罚
                        if (from.Y != innerMergeY && from.X != to.X)
                        {
                            return 10.0f;
                        }
                    }
                    return 0f;
                };

                foreach (var pt in block.Grids)
                {
                    // 阶段 1：严格在所属等待区块网格内部流转，优先遵循平行独立车道导流规则
                    var result = astar.PlanPath(map, pt, pickPos, p => !block.GridSet.Contains(p) && p != pickPos, waitingZoneFlowCost);
                    if (!result.Success || result.Path == null || result.Path.Count == 0)
                    {
                        // 阶段 2：退化至全图等待区网格内部流转
                        result = astar.PlanPath(map, pt, pickPos, p => !_waitingGrids.Contains(p) && p != pickPos);
                    }
                    if (!result.Success || result.Path == null || result.Path.Count == 0)
                    {
                        // 阶段 3：允许通过外部普通通行道路到达该上货口
                        result = astar.PlanPath(map, pt, pickPos);
                    }

                    if (result.Success && result.Path != null && result.Path.Count > 0)
                    {
                        _pathsToPick[pt] = result.Path;
                    }
                    else
                    {
                        // 若无障碍阻隔，采用保底直达路径
                        _pathsToPick[pt] = new List<GridPoint> { pt, pickPos };
                    }
                }
            }

            // 3. 构建出站走廊集合与出站口网格：包含所有上货口自身及所有直达上货口的出站出口咽喉网格
            foreach (var pick in _pickStations)
            {
                _outboundCorridorGrids.Add(pick.Position);
            }
            foreach (var path in _pathsToPick.Values)
            {
                if (path.Count >= 2)
                {
                    var exitGrid = path[^2];
                    var pickGrid = path[^1];
                    _outboundCorridorGrids.Add(exitGrid);
                    _exitGrids.Add(exitGrid);
                    if (_pickStationByGrid.TryGetValue(pickGrid, out var pickSt))
                    {
                        _exitGridToPickStation[exitGrid] = pickSt;
                    }
                }
            }
        }

        public bool IsInWaitingZone(GridPoint pt)
        {
            // 校验指定栅格是否位于等待区内部。
            // pt: 待判断的二维栅格坐标。
            return _waitingGrids.Contains(pt);
        }

        public bool IsPickGrid(GridPoint pt)
        {
            // 校验指定栅格是否为任一上货区工位网格。
            return _pickStationByGrid.ContainsKey(pt);
        }

        public Station GetPickStationForExitGrid(GridPoint exitGrid)
        {
            // 获取指定出站咽喉网格所通向的绑定义上货工位。
            return _exitGridToPickStation.TryGetValue(exitGrid, out var st) ? st : null;
        }

        public Station GetBoundPickStation(GridPoint waitingGrid)
        {
            // 获取指定等待栅格所属区块绑定的邻接上货工位。
            return _blockByGrid.TryGetValue(waitingGrid, out var block) ? block.BoundPickStation : _pickStations.FirstOrDefault();
        }

        public GridPoint GetPickGridForGrid(GridPoint waitingGrid)
        {
            // 获取指定等待栅格对应绑定的上货口网格坐标。
            return _blockByGrid.TryGetValue(waitingGrid, out var block) ? block.PickGrid : _pickGrid;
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
            // 获取指定等待栅格直达其绑定上货工位的离线预计算固定路径。
            // from: 起始等待栅格。
            if (_pathsToPick.TryGetValue(from, out var path))
            {
                return path;
            }
            return new List<GridPoint> { from, GetPickGridForGrid(from) };
        }

        public GridPoint? FindBestAvailableWaitingGrid(IEnumerable<GridPoint> occupiedOrReservedGrids)
        {
            // 寻找等待区中未被占用且距离其绑定上货口曼哈顿距离最小的最佳空闲等待格。
            // occupiedOrReservedGrids: 当前已被其他小车物理占有或预约锁定的栅格集合。
            var occupiedSet = occupiedOrReservedGrids != null
                ? new HashSet<GridPoint>(occupiedOrReservedGrids)
                : new HashSet<GridPoint>();

            return _waitingGrids
                .Where(g => !occupiedSet.Contains(g))
                .OrderBy(g => g.ManhattanDistance(GetPickGridForGrid(g)))
                .ThenBy(g => g.Y)
                .ThenBy(g => g.X)
                .Cast<GridPoint?>()
                .FirstOrDefault();
        }

        public GridPoint? FindBestWaitingGridForReturn(IEnumerable<GridPoint> occupiedOrReservedGrids)
        {
            // 兼容性重载：寻找等待区中未被占用且远离上货口就远排队的最佳空闲等待格。
            // occupiedOrReservedGrids: 当前已被其他小车物理占有或预约锁定的栅格集合。
            return FindBestWaitingGridForReturn(null, occupiedOrReservedGrids, null);
        }

        public GridPoint? FindBestWaitingGridForReturn(GridPoint? robotGrid, IEnumerable<GridPoint> occupiedOrReservedGrids)
        {
            // 兼容性重载：根据就近原则与等待区块负荷选择目标等待区块，并在区块内按远离上货口就远原则选择具体排队栅格。
            // robotGrid: 小车当前所在栅格（可选）；occupiedOrReservedGrids: 已被物理占有或预约锁定的栅格集合。
            return FindBestWaitingGridForReturn(robotGrid, occupiedOrReservedGrids, null);
        }

        public WaitingZoneBlock GetBlockByGrid(GridPoint pt)
        {
            // 获取指定网格所属的等待区块，若不属于任何等待区则返回 null。
            // pt: 待查询的二维网格坐标。
            return _blockByGrid.TryGetValue(pt, out var b) ? b : _blocks.FirstOrDefault(b => b.GridSet.Contains(pt));
        }

        public IReadOnlyCollection<GridPoint> GetForbiddenGridsForBlock(int targetBlockId)
        {
            // 获取除目标等待区块以外的所有其他等待区块的全部栅格集合（用于防跨区借道隔离）。
            // targetBlockId: 允许通行的目标等待区块编号。
            var forbidden = new HashSet<GridPoint>();
            foreach (var b in _blocks)
            {
                if (b.Id != targetBlockId)
                {
                    forbidden.UnionWith(b.Grids);
                }
            }
            return forbidden;
        }

        public GridPoint? FindBestWaitingGridForReturn(
            GridPoint? robotGrid,
            IEnumerable<GridPoint> occupiedOrReservedGrids,
            IEnumerable<GridPoint> pendingReturnTargets,
            int? lockedBlockId = null)
        {
            // 根据连续物理区块划分、目标区块永久锁定、1/3 返航目标极差动态削峰平抑及就近原则择优选择目标排队栅格。
            // robotGrid: 小车当前所在栅格（可选）; occupiedOrReservedGrids: 已被物理占有或预约锁定的栅格集合; pendingReturnTargets: 当前已分配给在途返航车的目标栅格集合; lockedBlockId: 可选的已永久锁定目标区块编号。
            var occupiedSet = occupiedOrReservedGrids != null
                ? new HashSet<GridPoint>(occupiedOrReservedGrids)
                : new HashSet<GridPoint>();

            var pendingSet = pendingReturnTargets != null
                ? new HashSet<GridPoint>(pendingReturnTargets)
                : new HashSet<GridPoint>();

            if (_blocks.Count == 0) return null;

            // 1. 若小车已锁定目标区块，严格仅在该指定区块内部选位，坚决禁止跨区块重分配与 1/3 平抑
            if (lockedBlockId.HasValue)
            {
                var lockedBlock = _blocks.FirstOrDefault(b => b.Id == lockedBlockId.Value);
                if (lockedBlock != null)
                {
                    var freeInLocked = lockedBlock.Grids.Where(g => !occupiedSet.Contains(g)).ToList();
                    if (freeInLocked.Count > 0)
                    {
                        return PickFarthestGridFromPick(freeInLocked, lockedBlock);
                    }
                }
                return null;
            }

            // 2. 统计各连续区块的空闲车位 (未被物理占用且未被设置为返航目标点) 与已设返航目标数
            var blockStats = _blocks.Select(b =>
            {
                var freeGrids = b.Grids.Where(g => !occupiedSet.Contains(g)).ToList();
                int targetCount = b.Grids.Count(g => pendingSet.Contains(g));
                return new
                {
                    Block = b,
                    FreeGrids = freeGrids,
                    FreeCount = freeGrids.Count,
                    TargetCount = targetCount
                };
            }).ToList();

            var blocksWithFree = blockStats.Where(bs => bs.FreeCount > 0).ToList();
            if (blocksWithFree.Count == 0) return null;

            // 若仅有一个区块有空位，直接选用该区块
            if (blocksWithFree.Count == 1)
            {
                return PickFarthestGridFromPick(blocksWithFree[0].FreeGrids, blocksWithFree[0].Block);
            }

            // 2. 检查是否所有区块均有空位
            bool allBlocksHaveFree = blocksWithFree.Count == _blocks.Count;
            WaitingZoneBlock selectedBlock = null;

            if (allBlocksHaveFree)
            {
                // 检查不同区块间已被小车设置为返航目标点的数量极差
                int maxTarget = blockStats.Max(bs => bs.TargetCount);
                int minTarget = blockStats.Min(bs => bs.TargetCount);
                int targetDiff = maxTarget - minTarget;

                // 判断差额是否大于任意区块总栅格数的 1/3 (严格按照区块总栅格数 1/3 门限判定)
                bool isImbalanced = false;
                foreach (var bs in blockStats)
                {
                    if (targetDiff > (bs.Block.TotalCount / 3.0))
                    {
                        isImbalanced = true;
                        break;
                    }
                }

                if (isImbalanced)
                {
                    // 触发负荷失衡削峰平谷：选择空闲等待栅格最多的区块
                    var bestFreeStat = blocksWithFree
                        .OrderByDescending(bs => bs.FreeCount)
                        .ThenBy(bs => bs.TargetCount)
                        .First();
                    selectedBlock = bestFreeStat.Block;
                }
            }

            // 3. 未触发失衡平抑（或部分区块满员但仍有多个区块可选）：遵循就近原则
            if (selectedBlock == null)
            {
                if (robotGrid.HasValue)
                {
                    var rPos = robotGrid.Value;
                    // 以小车当前位置到区块候选空闲网格的最小曼哈顿距离作为就近判据
                    selectedBlock = blocksWithFree
                        .OrderBy(bs => bs.FreeGrids.Min(g => g.ManhattanDistance(rPos)))
                        .ThenByDescending(bs => bs.FreeCount)
                        .First().Block;
                }
                else
                {
                    selectedBlock = blocksWithFree
                        .OrderByDescending(bs => bs.FreeCount)
                        .First().Block;
                }
            }

            var chosenStat = blocksWithFree.First(bs => bs.Block == selectedBlock);
            return PickFarthestGridFromPick(chosenStat.FreeGrids, chosenStat.Block);
        }

        private GridPoint? PickFarthestGridFromPick(List<GridPoint> candidates, WaitingZoneBlock block)
        {
            // 在候选网格中按就远原则（距所属区块绑定的上货工位曼哈顿距离最大）选择队尾排队格。
            // candidates: 候选网格列表; block: 所属的连续等待区块。
            if (candidates == null || candidates.Count == 0) return null;

            var pickGrid = block?.PickGrid ?? _pickGrid;
            bool isEastOfPick = block != null ? (block.AverageX > pickGrid.X) : false;

            if (isEastOfPick)
            {
                return candidates
                    .OrderByDescending(g => g.ManhattanDistance(pickGrid))
                    .ThenByDescending(g => g.X)
                    .ThenByDescending(g => g.Y)
                    .Cast<GridPoint?>()
                    .FirstOrDefault();
            }

            return candidates
                .OrderByDescending(g => g.ManhattanDistance(pickGrid))
                .ThenBy(g => g.X)
                .ThenByDescending(g => g.Y)
                .Cast<GridPoint?>()
                .FirstOrDefault();
        }
    }

    /// <summary>
    /// 物理连续的等待区块实体，由空间 4-邻接连续的等待栅格聚类构成，并与邻接的上货工位绑定。
    /// </summary>
    public sealed class WaitingZoneBlock
    {
        public int Id { get; }
        public IReadOnlyList<GridPoint> Grids { get; }
        public HashSet<GridPoint> GridSet { get; }
        public int TotalCount => Grids.Count;
        public float AverageX { get; }
        public Station BoundPickStation { get; }
        public GridPoint PickGrid => BoundPickStation?.Position ?? default;
        public GridPoint EntryGrid { get; }
        public bool IsAdjacentToPick => BoundPickStation != null && GridSet.Any(g => g.ManhattanDistance(BoundPickStation.Position) == 1);

        public WaitingZoneBlock(int id, IEnumerable<GridPoint> grids, Station boundPickStation = null, GridPoint? entryGrid = null)
        {
            // 初始化物理连续的等待区块实体并记录绑定的邻接上货口与入口。
            // id: 区块唯一编号; grids: 该区块包含的所有连续栅格坐标序列; boundPickStation: 绑定的邻接上货工位; entryGrid: 该区块入口网格。
            Id = id;
            var list = grids != null ? grids.ToList() : new List<GridPoint>();
            Grids = list;
            GridSet = new HashSet<GridPoint>(list);
            AverageX = list.Count > 0 ? (float)list.Average(g => g.X) : 0f;
            BoundPickStation = boundPickStation;
            EntryGrid = entryGrid ?? default;
        }
    }
}
