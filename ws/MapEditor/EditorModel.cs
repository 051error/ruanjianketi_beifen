using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;

namespace WarehouseGridSimulation.MapEditor
{
    /// <summary>
    /// 当前选中的绘制笔刷类型。
    /// </summary>
    public enum BrushType
    {
        Select,
        Obstacle,
        PickStation,
        DropStation,
        WaitingStation,
        Robot,
        Eraser
    }

    /// <summary>
    /// 地图编辑器的状态模型与撤销重做管理。
    /// </summary>
    public class EditorModel
    {
        private readonly Stack<string> _undoStack = new Stack<string>();
        private readonly Stack<string> _redoStack = new Stack<string>();
        private const int MaxHistory = 50;

        public MapData CurrentMap { get; private set; }
        public BrushType CurrentBrush { get; set; } = BrushType.Obstacle;
        public string RobotOrientation { get; set; } = "Up";
        public bool IsDirty { get; private set; }
        public string CurrentFilePath { get; set; }

        public event Action MapChanged;
        public event Action HistoryChanged;

        public bool CanUndo => _undoStack.Count > 0;
        public bool CanRedo => _redoStack.Count > 0;

        public EditorModel()
        {
            // 初始化编辑器模型并装载默认空地图。
            NewMap("WarehouseMap", 30, 30, 0.55f);
        }

        public void NewMap(string name, int width, int height, float cellSize)
        {
            // 创建新的空地图并清空撤销重做栈。
            // name: 地图名称; width: 栅格宽度; height: 栅格高度; cellSize: 单个栅格物理米数。
            CurrentMap = new MapData
            {
                Name = string.IsNullOrWhiteSpace(name) ? "WarehouseMap" : name,
                Width = Math.Max(1, width),
                Height = Math.Max(1, height),
                CellSizeMeters = cellSize > 0.05f ? cellSize : 0.55f,
                Obstacles = new List<PointDto>(),
                Stations = new List<StationDto>(),
                InitialRobots = new List<RobotInitialDto>()
            };

            CurrentFilePath = null;
            IsDirty = false;
            _undoStack.Clear();
            _redoStack.Clear();
            NotifyAll();
        }

        public void LoadMap(MapData mapData, string filePath)
        {
            // 载入现有的地图数据对象并重置编辑历史。
            // mapData: 待加载的地图数据; filePath: 关联的文件绝对路径。
            CurrentMap = CloneMap(mapData);
            CurrentFilePath = filePath;
            IsDirty = false;
            _undoStack.Clear();
            _redoStack.Clear();
            NotifyAll();
        }

        public void ResizeMap(int newWidth, int newHeight)
        {
            // 调整地图网格尺寸并裁剪越界的元素。
            // newWidth: 新宽度; newHeight: 新高度。
            if (newWidth <= 0 || newHeight <= 0) return;
            if (CurrentMap.Width == newWidth && CurrentMap.Height == newHeight) return;

            PushUndoSnapshot();
            CurrentMap.Width = newWidth;
            CurrentMap.Height = newHeight;

            CurrentMap.Obstacles.RemoveAll(o => o.X >= newWidth || o.Y >= newHeight);
            CurrentMap.Stations.RemoveAll(s => s.X >= newWidth || s.Y >= newHeight);
            CurrentMap.InitialRobots.RemoveAll(r => r.X >= newWidth || r.Y >= newHeight);

            MarkDirty();
            NotifyAll();
        }

        public void ClearContent()
        {
            // 清空当前地图上的所有障碍物、站点与机器人。
            PushUndoSnapshot();
            CurrentMap.Obstacles.Clear();
            CurrentMap.Stations.Clear();
            CurrentMap.InitialRobots.Clear();
            MarkDirty();
            NotifyAll();
        }

        public bool ApplyBrush(int x, int y, bool isRightClick)
        {
            // 根据当前选中的笔刷类型修改指定网格单元的内容。
            // x: 栅格水平坐标; y: 栅格垂直坐标; isRightClick: 是否为鼠标右键擦除操作。
            if (x < 0 || x >= CurrentMap.Width || y < 0 || y >= CurrentMap.Height) return false;

            BrushType brush = isRightClick ? BrushType.Eraser : CurrentBrush;
            if (brush == BrushType.Select) return false;

            PushUndoSnapshot();
            bool changed = ExecuteCellModification(x, y, brush);
            if (!changed)
            {
                // 如果没有产生实质改变，丢弃多余快照
                if (_undoStack.Count > 0) _undoStack.Pop();
                return false;
            }

            MarkDirty();
            MapChanged?.Invoke();
            HistoryChanged?.Invoke();
            return true;
        }

        public void Undo()
        {
            // 回退到上一个地图快照状态。
            if (!CanUndo) return;

            string currentJson = JsonSerializer.Serialize(CurrentMap);
            _redoStack.Push(currentJson);

            string previousJson = _undoStack.Pop();
            CurrentMap = JsonSerializer.Deserialize<MapData>(previousJson);
            MarkDirty();
            NotifyAll();
        }

        public void Redo()
        {
            // 前进到重做栈中的下一个地图快照状态。
            if (!CanRedo) return;

            string currentJson = JsonSerializer.Serialize(CurrentMap);
            _undoStack.Push(currentJson);

            string nextJson = _redoStack.Pop();
            CurrentMap = JsonSerializer.Deserialize<MapData>(nextJson);
            MarkDirty();
            NotifyAll();
        }

        public void MarkSaved(string savedFilePath)
        {
            // 标记当前地图已保存并更新文件关联。
            // savedFilePath: 保存的目标文件路径。
            CurrentFilePath = savedFilePath;
            IsDirty = false;
            HistoryChanged?.Invoke();
        }

        private bool ExecuteCellModification(int x, int y, BrushType brush)
        {
            // 在目标网格执行具体的增删改操作。
            // x: 栅格 X 坐标; y: 栅格 Y 坐标; brush: 执行的笔刷操作类型。
            bool modified = false;

            // 橡皮擦操作
            if (brush == BrushType.Eraser)
            {
                int obsRemoved = CurrentMap.Obstacles.RemoveAll(o => o.X == x && o.Y == y);
                int stRemoved = CurrentMap.Stations.RemoveAll(s => s.X == x && s.Y == y);
                int rbRemoved = CurrentMap.InitialRobots.RemoveAll(r => r.X == x && r.Y == y);
                return (obsRemoved + stRemoved + rbRemoved) > 0;
            }

            // 障碍物操作
            if (brush == BrushType.Obstacle)
            {
                if (CurrentMap.Obstacles.Any(o => o.X == x && o.Y == y)) return false;

                // 放置障碍物时需先清除该格上的站点和机器人
                CurrentMap.Stations.RemoveAll(s => s.X == x && s.Y == y);
                CurrentMap.InitialRobots.RemoveAll(r => r.X == x && r.Y == y);
                CurrentMap.Obstacles.Add(new PointDto { X = x, Y = y });
                return true;
            }

            // 站点操作 (Pick, Drop, Waiting)
            if (brush == BrushType.PickStation || brush == BrushType.DropStation || brush == BrushType.WaitingStation)
            {
                string targetType = brush == BrushType.PickStation ? "Pick" : (brush == BrushType.DropStation ? "Drop" : "Waiting");
                var existingStation = CurrentMap.Stations.FirstOrDefault(s => s.X == x && s.Y == y);
                if (existingStation != null && string.Equals(existingStation.Type, targetType, StringComparison.OrdinalIgnoreCase))
                {
                    return false;
                }

                // 移除原有的障碍物与旧站点
                CurrentMap.Obstacles.RemoveAll(o => o.X == x && o.Y == y);
                CurrentMap.Stations.RemoveAll(s => s.X == x && s.Y == y);

                int nextId = GenerateNextStationId();
                string namePrefix = targetType == "Pick" ? "上货区" : (targetType == "Drop" ? "卸货区" : "等待位");
                CurrentMap.Stations.Add(new StationDto
                {
                    Id = nextId,
                    Name = $"{namePrefix}-{nextId}",
                    Type = targetType,
                    X = x,
                    Y = y
                });
                return true;
            }

            // 机器人操作
            if (brush == BrushType.Robot)
            {
                // 机器人不能位于障碍物中
                CurrentMap.Obstacles.RemoveAll(o => o.X == x && o.Y == y);

                var existingRobot = CurrentMap.InitialRobots.FirstOrDefault(r => r.X == x && r.Y == y);
                if (existingRobot != null)
                {
                    // 若已存在机器人，则切换其朝向或更新朝向
                    if (existingRobot.Orientation == RobotOrientation) return false;
                    existingRobot.Orientation = RobotOrientation;
                    return true;
                }

                int nextRobotId = GenerateNextRobotId();
                CurrentMap.InitialRobots.Add(new RobotInitialDto
                {
                    Id = nextRobotId,
                    X = x,
                    Y = y,
                    Orientation = RobotOrientation
                });
                return true;
            }

            return modified;
        }

        private int GenerateNextStationId()
        {
            // 计算并返回下一个未占用的站点正整数编号。
            if (CurrentMap.Stations == null || CurrentMap.Stations.Count == 0) return 1;
            return CurrentMap.Stations.Max(s => s.Id) + 1;
        }

        private int GenerateNextRobotId()
        {
            // 计算并返回下一个未占用的机器人正整数编号。
            if (CurrentMap.InitialRobots == null || CurrentMap.InitialRobots.Count == 0) return 1;
            return CurrentMap.InitialRobots.Max(r => r.Id) + 1;
        }

        private void PushUndoSnapshot()
        {
            // 保存当前地图快照至撤销栈并清除重做栈。
            string snapshot = JsonSerializer.Serialize(CurrentMap);
            _undoStack.Push(snapshot);
            if (_undoStack.Count > MaxHistory)
            {
                var list = _undoStack.ToList();
                list.RemoveAt(list.Count - 1);
                _undoStack.Clear();
                for (int i = list.Count - 1; i >= 0; i--) _undoStack.Push(list[i]);
            }
            _redoStack.Clear();
        }

        private void MarkDirty()
        {
            // 标记地图数据存在未保存变更。
            IsDirty = true;
        }

        private void NotifyAll()
        {
            // 触发地图及操作历史变更事件通知。
            MapChanged?.Invoke();
            HistoryChanged?.Invoke();
        }

        private static MapData CloneMap(MapData source)
        {
            // 深度克隆一份地图数据对象。
            // source: 源地图对象。
            if (source == null) return null;
            string json = JsonSerializer.Serialize(source);
            return JsonSerializer.Deserialize<MapData>(json);
        }
    }
}
