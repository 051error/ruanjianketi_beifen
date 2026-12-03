using System;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;

namespace WarehouseGridSimulation.Core.Traffic
{
    /// <summary>
    /// 自适应等待区交通拓扑策略，根据传入地图的站点布局动态计算主航道、缓冲泊位与单向进出引导链条。
    /// </summary>
    public class AdaptiveWaitingZoneTopologyPolicy : ISortingTopologyPolicy
    {
        private readonly HashSet<GridPoint> _waitingGrids = new HashSet<GridPoint>();
        private readonly Dictionary<GridPoint, GridPoint> _fixedRoute = new Dictionary<GridPoint, GridPoint>();
        private readonly GridPoint _entryGrid;
        private readonly GridPoint _exitGrid;
        private readonly GridPoint _pickGrid;
        private readonly int _minX;
        private readonly int _maxX;
        private readonly int _minY;
        private readonly int _maxY;

        public GridPoint EntryGrid => _entryGrid;
        public GridPoint ExitGrid => _exitGrid;
        public GridPoint PickGrid => _pickGrid;
        public int MinX => _minX;
        public int MaxX => _maxX;
        public int MinY => _minY;
        public int MaxY => _maxY;

        public AdaptiveWaitingZoneTopologyPolicy(GridMap map)
        {
            // 初始化自适应等待区拓扑策略并动态推导交通引导流向图。
            // map: 仓储栅格地图对象。
            if (map == null) throw new ArgumentNullException(nameof(map));

            var waitingStations = map.WaitingStations.ToList();
            if (waitingStations.Count == 0)
            {
                throw new InvalidOperationException("地图中未配置任何等待区站点 (StationType.Waiting)");
            }

            var pickStation = map.PickStations.FirstOrDefault();
            if (pickStation == null)
            {
                throw new InvalidOperationException("地图中未配置上货区站点 (StationType.Pick)");
            }

            _pickGrid = pickStation.Position;
            foreach (var st in waitingStations)
            {
                _waitingGrids.Add(st.Position);
            }

            _minX = waitingStations.Min(s => s.Position.X);
            _maxX = waitingStations.Max(s => s.Position.X);
            _minY = waitingStations.Min(s => s.Position.Y);
            _maxY = waitingStations.Max(s => s.Position.Y);

            // 1. 自适应寻找唯一出口：选取等待区中与上货区距离最近且相邻的等待栅格
            _exitGrid = waitingStations
                .OrderBy(s => s.Position.ManhattanDistance(_pickGrid))
                .ThenBy(s => s.Position.X)
                .First().Position;

            // 2. 检查是否为标准 2 行规则矩形（如默认仓储地图）：优先保持主航道向东+缓冲位汇入规范
            bool isStandardTwoRow = (_maxY - _minY == 1) && waitingStations.All(s => s.Position.Y == _minY || s.Position.Y == _maxY);

            if (isStandardTwoRow)
            {
                int mainLaneY = (_exitGrid.Y == _maxY) ? _minY : _maxY;
                int bufferLaneY = (mainLaneY == _minY) ? _maxY : _minY;
                _entryGrid = new GridPoint(_minX, mainLaneY);

                // 主航道由西向东流水
                for (int x = _minX; x < _maxX; x++)
                {
                    var cur = new GridPoint(x, mainLaneY);
                    var next = new GridPoint(x + 1, mainLaneY);
                    if (_waitingGrids.Contains(cur) && _waitingGrids.Contains(next))
                    {
                        _fixedRoute[cur] = next;
                    }
                }

                // 主航道末端连接至出口
                var mainLaneEnd = new GridPoint(_maxX, mainLaneY);
                if (mainLaneEnd != _exitGrid && _waitingGrids.Contains(mainLaneEnd))
                {
                    _fixedRoute[mainLaneEnd] = _exitGrid;
                }

                // 缓冲位垂直汇入主航道
                int verticalStep = (mainLaneY > bufferLaneY) ? 1 : -1;
                for (int x = _minX; x <= _maxX; x++)
                {
                    var buf = new GridPoint(x, bufferLaneY);
                    if (buf == _exitGrid) continue;
                    if (_waitingGrids.Contains(buf))
                    {
                        var target = new GridPoint(x, bufferLaneY + verticalStep);
                        if (_waitingGrids.Contains(target))
                        {
                            _fixedRoute[buf] = target;
                        }
                    }
                }
            }
            else
            {
                // 通用拓扑图推导 (兼容 1 行、3 行及复杂多行排布)：采用从出口逆向的有向流水拓扑树
                var queue = new Queue<GridPoint>();
                var visited = new HashSet<GridPoint>();
                queue.Enqueue(_exitGrid);
                visited.Add(_exitGrid);

                var dirs = new[] { new GridPoint(1, 0), new GridPoint(-1, 0), new GridPoint(0, 1), new GridPoint(0, -1) };
                GridPoint furthestGrid = _exitGrid;
                int maxDist = 0;
                var distMap = new Dictionary<GridPoint, int> { [_exitGrid] = 0 };

                while (queue.Count > 0)
                {
                    var u = queue.Dequeue();
                    int d = distMap[u];
                    if (d > maxDist)
                    {
                        maxDist = d;
                        furthestGrid = u;
                    }

                    foreach (var dir in dirs)
                    {
                        var v = new GridPoint(u.X + dir.X, u.Y + dir.Y);
                        if (_waitingGrids.Contains(v) && !visited.Contains(v))
                        {
                            visited.Add(v);
                            distMap[v] = d + 1;
                            _fixedRoute[v] = u; // v 的单向流水下一步指向 u (朝出口前进)
                            queue.Enqueue(v);
                        }
                    }
                }

                _entryGrid = furthestGrid;
            }

            // 出口直通上货区
            _fixedRoute[_exitGrid] = _pickGrid;
        }

        public bool IsInWaitingZone(GridPoint pt)
        {
            // 判断指定栅格是否属于等待区范围。
            // pt: 待判断的二维栅格坐标。
            return _waitingGrids.Contains(pt);
        }

        public GridPoint? GetNextFixedStepInWaitingZone(GridPoint current)
        {
            // 获取小车在等待区内的下一步单向定线目标栅格。
            // current: 当前所在栅格坐标。
            if (_fixedRoute.TryGetValue(current, out var next))
            {
                return next;
            }
            return null;
        }

        public GridPoint GetWaitingZoneEntry()
        {
            // 获取等待区自适应推导的唯一进站入口栅格。
            return _entryGrid;
        }

        public GridPoint GetWaitingZoneExit()
        {
            // 获取等待区自适应推导的唯一出站出口栅格。
            return _exitGrid;
        }

        public bool IsMoveAllowed(GridPoint from, GridPoint to)
        {
            // 校验两栅格之间的移动是否符合等待区单向定线与虚拟墙边界规范。
            // from: 起始栅格坐标; to: 目标栅格坐标。
            bool fromIn = IsInWaitingZone(from);
            bool toIn = IsInWaitingZone(to);

            // 场景 1：完全在等待区外部的移动，不归等待区内部定线规则约束
            if (!fromIn && !toIn)
            {
                return true;
            }

            // 场景 2：从外部进入等待区，必须且只能从入口进入
            if (!fromIn && toIn)
            {
                return to == _entryGrid;
            }

            // 场景 3：从等待区离开，必须且只能从出口直达上货区
            if (fromIn && !toIn)
            {
                return from == _exitGrid && to == _pickGrid;
            }

            // 场景 4：等待区内部移动，必须完全契合单向定线有向图，严禁逆行或跨道
            if (_fixedRoute.TryGetValue(from, out var expectedNext))
            {
                return to == expectedNext;
            }

            return false;
        }
    }
}
