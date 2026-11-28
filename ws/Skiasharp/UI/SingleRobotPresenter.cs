using System;
using System.Drawing;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Skia.UI.Presentation;

namespace WarehouseGridSimulation.Skia.UI
{
    /// <summary>
    /// 单机导航与交互逻辑呈现器。
    /// </summary>
    public sealed class SingleRobotPresenter
    {
        private readonly SimulationApp _app;
        private readonly ISingleRobotView _view;
        private readonly IUserNotificationSink _notifications;
        private IPathPlanner _planner = new AStarPlanner();

        public Point? SelectedTarget { get; private set; }

        public SingleRobotPresenter(SimulationApp app, ISingleRobotView view, IUserNotificationSink notifications)
        {
            // 初始化单机导航呈现器。
            // app: 仿真应用门面；view: 单机状态视图；notifications: 业务通知输出。
            _app = app ?? throw new ArgumentNullException(nameof(app));
            _view = view ?? throw new ArgumentNullException(nameof(view));
            _notifications = notifications ?? throw new ArgumentNullException(nameof(notifications));
        }

        public void SelectPlanner(IPathPlanner planner)
        {
            // 在导航空闲时更新默认单机路径规划器。
            // planner: 用户选择的路径规划器。
            if (planner == null || _app.PrimaryRobotId is not int robotId || _app.IsRobotNavigating(robotId)) return;
            _planner = planner;
            _app.SetDefaultPathPlanner(planner);
        }

        public void OnGridClicked(Point clickedPoint)
        {
            // 处理用户点击的单机目标网格。
            // clickedPoint: 用户选择的离散目标坐标。
            if (SelectedTarget == clickedPoint)
            {
                HandleCancelNavigation();
                return;
            }
            SelectedTarget = clickedPoint;
            float cellSize = _app.CurrentMap?.CellSizeMeters ?? 0.55f;
            _view.ShowStatus(new UiStatus($"目标网格: [{clickedPoint.X}, {clickedPoint.Y}] ({(clickedPoint.X + 0.5f) * cellSize:F2}m, {(clickedPoint.Y + 0.5f) * cellSize:F2}m)", UiStatusTone.Info));
            if (_app.PrimaryRobotId is int robotId && _app.IsRobotNavigating(robotId)) _app.NavigateRobot(robotId, new GridPoint(clickedPoint.X, clickedPoint.Y), _planner);
        }

        public void HandleStartNavigation()
        {
            // 启动当前选定目标的单机自动导航。
            if (_app.PrimaryRobotId is not int robotId) return;
            if (_app.IsRobotNavigating(robotId)) return;
            if (!SelectedTarget.HasValue)
            {
                _notifications.Show(new UiNotification("请先在地图中单击任意网格以设定目标点！", "提示", UiNotificationSeverity.Information));
                return;
            }
            var robot = _app.Robots.Count > 0 ? _app.Robots[0] : null;
            Point target = SelectedTarget.Value;
            if (robot != null && robot.GridPosition.X == target.X && robot.GridPosition.Y == target.Y)
            {
                _notifications.Show(new UiNotification("机器人当前已处于目标点网格！", "提示", UiNotificationSeverity.Information));
                return;
            }
            var result = _app.NavigateRobot(robotId, new GridPoint(target.X, target.Y), _planner);
            if (result.Success)
            {
                _view.ShowStatus(new UiStatus($"导航中: [{robot.GridPosition.X},{robot.GridPosition.Y}] -> [{target.X},{target.Y}]", UiStatusTone.Success));
            }
            else
            {
                _notifications.Show(new UiNotification($"未找到到达目标点的连通路径！\n{result.Message}", "寻路失败", UiNotificationSeverity.Warning));
            }
        }

        public void HandleCancelNavigation()
        {
            // 取消当前单机导航并清除选定目标。
            SelectedTarget = null;
            if (_app.PrimaryRobotId is int robotId) _app.CancelNavigation(robotId);
            _view.ShowStatus(new UiStatus("已取消导航 (停在安全栅格)", UiStatusTone.Warning));
        }

        public void ResetTarget()
        {
            // 清除目标选择并恢复默认提示。
            SelectedTarget = null;
            _view.ShowStatus(new UiStatus("未设置目标 (在地图中单击网格)", UiStatusTone.Neutral));
        }

        public void ShowResetStatus(GridPoint initialGrid)
        {
            // 显示机器人复位后的初始位置提示。
            // initialGrid: 已应用的初始栅格。
            SelectedTarget = null;
            _view.ShowStatus(new UiStatus($"已复位到初始位 [{initialGrid.X}, {initialGrid.Y}]", UiStatusTone.Neutral));
        }

        public void UpdateTickState()
        {
            // 同步单机导航状态和控件可用性。
            if (_app.PrimaryRobotId is not int robotId) return;
            bool isMoving = _app.IsRobotNavigating(robotId);
            _view.SetNavigationControlsEnabled(!isMoving, !isMoving);
            if (isMoving && SelectedTarget.HasValue) _view.ShowStatus(new UiStatus($"自动导航中 -> [{SelectedTarget.Value.X}, {SelectedTarget.Value.Y}]", UiStatusTone.Info));
            else if (!isMoving && SelectedTarget.HasValue && _app.Robots.Count > 0)
            {
                var robot = _app.Robots[0];
                if (robot.GridPosition.X == SelectedTarget.Value.X && robot.GridPosition.Y == SelectedTarget.Value.Y) _view.ShowStatus(new UiStatus($"已到达目标点 [{SelectedTarget.Value.X}, {SelectedTarget.Value.Y}]", UiStatusTone.Success));
            }
        }
    }
}
