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
        private readonly List<WaitingZoneBlock> _blocks = new List<WaitingZoneBlock>();

        public GridPoint PickGrid => _pickGrid;
        public GridPoint EntryGrid => _entryGrid;
        public IReadOnlyCollection<GridPoint> WaitingGrids => _waitingGrids;
        public IReadOnlyCollection<GridPoint> OutboundCorridorGrids => _outboundCorridorGrids;
        public IReadOnlyCollection<GridPoint> ExitGrids => _exitGrids;
        public IReadOnlyList<WaitingZoneBlock> Blocks => _blocks;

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

            // 1. 基于 4-邻接连续性泛洪切分所有独立的等待区块 (Connected Components)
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

                _blocks.Add(new WaitingZoneBlock(blockId++, cluster));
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
            return _blocks.FirstOrDefault(b => b.GridSet.Contains(pt));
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
            // 在候选网格中按就远原则（距上货口曼哈顿距离最大）选择队尾排队格。
            // candidates: 候选网格列表; block: 所属的连续等待区块。
            if (candidates == null || candidates.Count == 0) return null;

            bool isEastOfPick = block != null ? (block.AverageX > _pickGrid.X) : false;

            if (isEastOfPick)
            {
                return candidates
                    .OrderByDescending(g => g.ManhattanDistance(_pickGrid))
                    .ThenByDescending(g => g.X)
                    .ThenByDescending(g => g.Y)
                    .Cast<GridPoint?>()
                    .FirstOrDefault();
            }

            return candidates
                .OrderByDescending(g => g.ManhattanDistance(_pickGrid))
                .ThenBy(g => g.X)
                .ThenByDescending(g => g.Y)
                .Cast<GridPoint?>()
                .FirstOrDefault();
        }
    }

    /// <summary>
    /// 物理连续的等待区块实体，由空间 4-邻接连续的等待栅格聚类构成。
    /// </summary>
    public sealed class WaitingZoneBlock
    {
        public int Id { get; }
        public IReadOnlyList<GridPoint> Grids { get; }
        public HashSet<GridPoint> GridSet { get; }
        public int TotalCount => Grids.Count;
        public float AverageX { get; }

        public WaitingZoneBlock(int id, IEnumerable<GridPoint> grids)
        {
            // 初始化物理连续的等待区块实体。
            // id: 区块唯一编号; grids: 该区块包含的所有连续栅格坐标序列。
            Id = id;
            var list = grids != null ? grids.ToList() : new List<GridPoint>();
            Grids = list;
            GridSet = new HashSet<GridPoint>(list);
            AverageX = list.Count > 0 ? (float)list.Average(g => g.X) : 0f;
        }
    }
}
