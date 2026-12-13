using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Tasks;
using WarehouseGridSimulation.Skia.Rendering;
using WarehouseGridSimulation.Skia.UI.Presentation;

namespace WarehouseGridSimulation.Skia.UI
{
    /// <summary>
    /// 协调窗口输入、业务呈现器与仿真应用门面。
    /// </summary>
    public sealed class SimulationUiController : IDisposable
    {
        private readonly SimulationApp _app;
        private readonly SingleRobotPresenter _singleRobotPresenter;
        private readonly MultiRobotPresenter _multiRobotPresenter;
        private bool _isManualForwardActive;
        private bool _isManualTurnLeftActive;
        private bool _isManualTurnRightActive;

        public SimulationMode CurrentMode { get; private set; } = SimulationMode.SingleRobot;
        public int? SelectedRobotId { get; private set; } = 1;
        public int? ManualOverrideRobotId { get; private set; }
        public bool IsManualExitAwaitingConfirmation => ManualOverrideRobotId.HasValue && _app.IsManualExitAwaitingConfirmation(ManualOverrideRobotId.Value);
        public bool CanEnterManualOverride => CurrentMode != SimulationMode.SingleRobot && SelectedRobotId.HasValue && !ManualOverrideRobotId.HasValue;
        public bool CanExitManualOverride => CurrentMode != SimulationMode.SingleRobot && ManualOverrideRobotId.HasValue;
        public Point? SelectedTarget => _singleRobotPresenter.SelectedTarget;
        public IReadOnlyList<Point> MultiTargets => _multiRobotPresenter.MultiTargets;
        public double MultiNavigationElapsedSeconds => CurrentMode == SimulationMode.Sorting
            ? (_app.Engine?.SimulationTime ?? 0.0)
            : _multiRobotPresenter.NavElapsedTime;
        public bool IsMultiNavigating => _multiRobotPresenter.IsMultiNavigating;
        public bool IsNavigationPaused => _multiRobotPresenter.IsNavigatingPaused;
        public int CompletedTaskCount => CurrentMode == SimulationMode.Sorting
            ? (_app.SortingTaskManager?.GetSnapshots().Count(t => t.Status == SortingTaskStatus.Completed) ?? 0)
            : _multiRobotPresenter.GetCompletedTasksCount();

        public double TaskEfficiencyPerMinute
        {
            get
            {
                if (CurrentMode == SimulationMode.Sorting)
                {
                    int completed = CompletedTaskCount;
                    double elapsed = _app.Engine?.SimulationTime ?? 0.0;
                    return elapsed >= 3.0 ? (completed * 60.0) / elapsed : 0.0;
                }
                return _multiRobotPresenter.TaskEfficiencyPerMinute;
            }
        }
        public bool IsEngineRunning => _app.Status.IsRunning;
        public bool IsEnginePaused => _app.Status.IsPaused;
        public ISortingTaskManager SortingTaskManager => _app.SortingTaskManager;
        public float RequestedSpeedMultiplier => _app.Status.RequestedSpeedMultiplier;
        public float EffectiveSpeedMultiplier => _app.Status.EffectiveSpeedMultiplier;
        public string SpeedLimitReason => _app.Status.SpeedLimitReason;
        public void SetSimulationSpeedMultiplier(float multiplier) => _app.SetSimulationSpeedMultiplier(multiplier);

        public float SortingLoadingDuration => _app.SortingTaskManager?.DefaultLoadingDuration ?? 2.0f;
        public float SortingUnloadingDuration => _app.SortingTaskManager?.DefaultUnloadingDuration ?? 2.0f;

        public void SetSortingStationDurations(float loadingSeconds, float unloadingSeconds)
        {
            _app.SortingTaskManager?.SetStationDurations(loadingSeconds, unloadingSeconds);
        }

        public SimulationUiController(SimulationApp app, ISingleRobotView singleRobotView, IMultiRobotView multiRobotView, IUserNotificationSink notifications)
        {
            // 初始化界面交互协调器。
            // app: 仿真应用门面；singleRobotView: 单机状态视图；multiRobotView: 多机状态视图；notifications: 业务通知输出。
            _app = app ?? throw new ArgumentNullException(nameof(app));
            _singleRobotPresenter = new SingleRobotPresenter(app, singleRobotView, notifications);
            _multiRobotPresenter = new MultiRobotPresenter(app, multiRobotView, notifications);
        }

        public void SelectRobot(int? robotId)
        {
            // 设定当前在状态列表或视口中选中的机器人编号。
            SelectedRobotId = robotId;
        }

        public void SelectMode(SimulationMode mode, int defaultRobotCount)
        {
            // 切换运行模式并应用对应的初始状态。
            // mode: 要进入的运行模式；defaultRobotCount: 初次进入多机或分拣模式时的默认数量。
            CurrentMode = mode;
            _app.CurrentMode = mode;
            _multiRobotPresenter.Mode = mode;
            if (mode == SimulationMode.SingleRobot)
            {
                ExitManualOverride();
                StopMultiNavigation();
                _multiRobotPresenter.ClearTargets();
                ResetPrimaryRobotPosition();
                SelectedRobotId = _app.PrimaryRobotId;
                _singleRobotPresenter.ResetTarget();
                return;
            }
            if (mode == SimulationMode.Sorting || _app.Robots.Count <= 1)
            {
                _multiRobotPresenter.GenerateRandomRobots(defaultRobotCount);
            }
            else
            {
                _multiRobotPresenter.SyncTargetsWithRobots();
            }
            SelectedRobotId = null;
        }

        public int? AddRobot()
        {
            // 在空闲网格新增一台机器人并同步多机/分拣目标分配。
            if (CurrentMode == SimulationMode.Sorting)
            {
                return _multiRobotPresenter.AddSortingRobot();
            }

            if (!_app.TryFindFreeGrid(out var freeGrid)) return null;
            int? newId = _app.AddRobot(freeGrid);
            if (newId.HasValue && CurrentMode != SimulationMode.SingleRobot)
            {
                _multiRobotPresenter.SyncTargetsWithRobots();
            }
            return newId;
        }

        public bool DeleteRobot(int robotId)
        {
            // 移除指定机器人并安全清理其在调度系统中的资源。
            if (ManualOverrideRobotId == robotId) ExitManualOverride();
            if (SelectedRobotId == robotId) SelectedRobotId = null;
            bool removed = _app.RemoveRobot(robotId);
            if (removed && CurrentMode != SimulationMode.SingleRobot)
            {
                _multiRobotPresenter.SyncTargetsWithRobots();
            }
            return removed;
        }

        public void ChangeRobotCount(int count) => RandomizeMultiRobotFleet(count);

        public void RandomizeMultiRobotFleet(int count)
        {
            // 重新随机部署多机机群。
            // count: 要部署的机器人数量。
            ExitManualOverride();
            SelectedRobotId = null;
            _multiRobotPresenter.GenerateRandomRobots(count);
        }

        public void SetEndlessMode(bool enabled) => _multiRobotPresenter.IsEndlessMode = enabled;

        public void StartMultiNavigation(IMultiAgentPathPlanner planner, MultiAgentPlanOptions options) => _multiRobotPresenter.HandleStartMultiNavigation(planner, options);
        public void StartSortingNavigation(IMultiAgentPathPlanner planner, MultiAgentPlanOptions options) => _multiRobotPresenter.HandleStartSortingNavigation(planner, options);
        public void StopMultiNavigation() => _multiRobotPresenter.HandleStopMultiNavigation();
        public void PauseMultiNavigation() => _multiRobotPresenter.PauseNavigation();
        public void ResumeMultiNavigation() => _multiRobotPresenter.ResumeNavigation();
        public void SelectSingleRobotAlgorithm(IPathPlanner planner) => _singleRobotPresenter.SelectPlanner(planner);
        public void SetSelectedTarget(Point target) => _singleRobotPresenter.OnGridClicked(target);
        public void StartSingleNavigation() => _singleRobotPresenter.HandleStartNavigation();
        public void CancelSingleNavigation() => _singleRobotPresenter.HandleCancelNavigation();

        public void LoadMapFromJson(string json, int defaultRobotCount = 5, string mapName = null)
        {
            // 加载新地图并清除旧仿真会话关联的界面状态，同时保持当前仿真模式不变。
            // json: 待加载地图的 JSON 文本; defaultRobotCount: 多机或分拣模式下的默认机器人数; mapName: 可选的覆盖地图名称。
            var currentMode = CurrentMode;
            _app.LoadMapFromJson(json, mapName);
            _app.SortingTaskManager?.Reset();
            _isManualForwardActive = false;
            _isManualTurnLeftActive = false;
            _isManualTurnRightActive = false;
            ManualOverrideRobotId = null;
            _multiRobotPresenter.ClearTargets();
            SelectMode(currentMode, defaultRobotCount);
        }

        public void EnterManualOverride()
        {
            // 确认当前选中小车进入人工接管状态。
            if (!CanEnterManualOverride || !SelectedRobotId.HasValue) return;
            if (_app.EnterManualOverride(SelectedRobotId.Value))
            {
                ManualOverrideRobotId = SelectedRobotId;
                _multiRobotPresenter.OnManualOverrideEntered(SelectedRobotId.Value);
            }
        }

        public void ExitManualOverride()
        {
            // 退出当前人工接管状态并清除长按控制信号。
            if (!ManualOverrideRobotId.HasValue) return;
            _app.ExitManualOverride(ManualOverrideRobotId.Value);
            _isManualForwardActive = false;
            _isManualTurnLeftActive = false;
            _isManualTurnRightActive = false;
        }

        public void SetManualDrive(ManualDriveAction action, bool active)
        {
            // 记录手动控制长按状态并立即下发控制意图。
            // action: 手动动作类型；active: 是否处于按下状态。
            int? targetRobotId = CurrentMode != SimulationMode.SingleRobot ? ManualOverrideRobotId : SelectedRobotId ?? _app.PrimaryRobotId;
            if (!targetRobotId.HasValue) return;
            bool isAlreadyActive = action switch
            {
                ManualDriveAction.Forward => _isManualForwardActive,
                ManualDriveAction.TurnLeft => _isManualTurnLeftActive,
                ManualDriveAction.TurnRight => _isManualTurnRightActive,
                _ => false
            };
            if (isAlreadyActive == active) return;
            if (action == ManualDriveAction.Forward) _isManualForwardActive = active;
            if (action == ManualDriveAction.TurnLeft) _isManualTurnLeftActive = active;
            if (action == ManualDriveAction.TurnRight) _isManualTurnRightActive = active;
            _app.ManualDriveRobot(targetRobotId.Value, action, active);
        }

        public void MaintainFrameState()
        {
            // 刷新当前模式呈现状态，手动指令由按键状态变化时一次性排入引擎队列。
            if (ManualOverrideRobotId.HasValue && !_app.IsManualOverrideActive(ManualOverrideRobotId.Value) && !_app.IsManualExitAwaitingConfirmation(ManualOverrideRobotId.Value))
            {
                ManualOverrideRobotId = null;
            }
            if (CurrentMode == SimulationMode.SingleRobot) _singleRobotPresenter.UpdateTickState();
            else _multiRobotPresenter.UpdateTickState();
        }

        public void HandleGridClick(Point clickedPoint)
        {
            // 根据点击栅格选择机器人或设置单机目标。
            // clickedPoint: 由画布坐标转换得到的网格坐标。
            if (_app.CurrentMap == null) return;
            var grid = new GridPoint(clickedPoint.X, clickedPoint.Y);
            if (_app.TryHitRobot(grid, out int robotId))
            {
                SelectedRobotId = (CurrentMode != SimulationMode.SingleRobot) && SelectedRobotId == robotId ? null : robotId;
                return;
            }
            if (CurrentMode == SimulationMode.SingleRobot && !_app.CurrentMap.IsObstacle(grid)) _singleRobotPresenter.OnGridClicked(clickedPoint);
            else if (CurrentMode != SimulationMode.SingleRobot) SelectedRobotId = null;
        }

        public void ResetPrimaryRobotPosition()
        {
            // 复位首台机器人并发布统一的状态提示。
            if (_app.ResetPrimaryRobotToInitialPose(out GridPoint grid)) _singleRobotPresenter.ShowResetStatus(grid);
        }

        public void AdjustRobotConfig(Action<RobotConfig> update) => _app.UpdateAllRobotConfigs(update);
        public void StartEngine() => _app.Start();
        public void TogglePause() => _app.TogglePause();
        public void StepEngine() => _app.Step();
        public void ResetEngine()
        {
            // 重置引擎前退出人工接管并清除手动长按状态。
            ExitManualOverride();
            _isManualForwardActive = false;
            _isManualTurnLeftActive = false;
            _isManualTurnRightActive = false;
            _app.Reset();
            SelectedRobotId = _app.PrimaryRobotId;
        }
        public void CreateRandomTask() => _app.CreateRandomTask();

        public void Dispose()
        {
            // 释放由协调器拥有的多机呈现器订阅。
            _multiRobotPresenter.Dispose();
        }
    }
}
