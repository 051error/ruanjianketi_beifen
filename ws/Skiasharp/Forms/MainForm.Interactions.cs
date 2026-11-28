using System;
using System.Drawing;
using System.IO;
using System.Windows.Forms;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Skia.Rendering;

namespace WarehouseGridSimulation.Skia.Forms
{
    public sealed partial class MainForm
    {
        private bool _chkShowPathChecked = true;
        private bool _chkShowTargetLinesChecked = true;

        private void HandleLoadMap()
        {
            // 选择、确认并加载新的地图 JSON 文件。
            using var dialog = new OpenFileDialog
            {
                Filter = "地图文件 (*.json)|*.json|所有文件 (*.*)|*.*",
                Title = "选择地图 JSON 文件"
            };
            if (dialog.ShowDialog(this) != DialogResult.OK) return;
            var confirmation = MessageBox.Show(
                this,
                "加载新地图将停止当前仿真，并清空路径、任务、机群、预约和调度统计。是否继续？",
                "确认加载地图",
                MessageBoxButtons.OKCancel,
                MessageBoxIcon.Warning);
            if (confirmation != DialogResult.OK) return;
            try
            {
                _uiController.LoadMapFromJson(File.ReadAllText(dialog.FileName));
                if (_cmbMode.SelectedIndex != 0) _cmbMode.SelectedIndex = 0;
                UpdateModeControlsLayout();
                CenterGridInView();
                _skiaCanvas?.Invalidate();
            }
            catch (Exception exception)
            {
                MessageBox.Show(this, $"地图加载失败：\n{exception.Message}", "地图加载失败", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            }
        }

        private void HandleConfirmManualControl()
        {
            // 确认选中小车进入人工接管状态。
            if (!_uiController.CanEnterManualOverride)
            {
                MessageBox.Show(this, "请先在地图中选中一台机器人。", "提示", MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }
            _uiController.EnterManualOverride();
            UpdateManualControlButtons();
            _skiaCanvas?.Invalidate();
        }

        private void HandleExitManualControl()
        {
            // 退出人工接管并要求后续重新进行 MAPF 规划。
            _uiController.ExitManualOverride();
            UpdateManualControlButtons();
            _skiaCanvas?.Invalidate();
        }

        private void UpdateManualControlButtons()
        {
            // 根据选中和人工接管状态更新多机手动控制按钮。
            if (_btnConfirmManualControl != null) _btnConfirmManualControl.Enabled = _uiController.CanEnterManualOverride;
            if (_btnExitManualControl != null)
            {
                _btnExitManualControl.Enabled = _uiController.CanExitManualOverride && !_uiController.IsManualExitAwaitingConfirmation;
                _btnExitManualControl.Text = _uiController.IsManualExitAwaitingConfirmation ? "归正至确认格..." : "退出手动控制";
            }
        }

        private void OnModeSelectedIndexChanged(object sender, EventArgs e)
        {
            // 切换右侧面板选择的仿真模式。
            _uiController.SelectMode(_cmbMode.SelectedIndex == 1 ? SimulationMode.MultiRobot : SimulationMode.SingleRobot, GetSelectedRobotCount());
            UpdateModeControlsLayout();
            UpdateManualControlButtons();
            _skiaCanvas?.Invalidate();
        }

        private void OnMultiAlgorithmSelectedIndexChanged(object sender, EventArgs e)
        {
            // 更新多机算法专属参数区域。
            UpdateMultiAlgoParamsVisibility();
            _skiaCanvas?.Invalidate();
        }

        private void OnRobotCountSelectedIndexChanged(object sender, EventArgs e)
        {
            // 根据新的数量重新生成机群。
            _uiController.ChangeRobotCount(GetSelectedRobotCount());
            _skiaCanvas?.Invalidate();
        }

        private int GetSelectedRobotCount()
        {
            // 返回当前选择的机器人数量。
            return _cmbRobotCount?.SelectedItem is int count ? count : 20;
        }

        private void HandleRandomizeRobots()
        {
            // 随机生成机群和对角目标。
            _uiController.RandomizeMultiRobotFleet(GetSelectedRobotCount());
            _skiaCanvas?.Invalidate();
        }

        private void HandleStartMultiNavigation()
        {
            // 读取控件配置并启动多机协同导航。
            var planner = _cmbMultiAlgorithm?.SelectedItem as IMultiAgentPathPlanner ?? MultiAgentPlannerRegistry.Default;
            _uiController.StartMultiNavigation(planner, new MultiAgentPlanOptions
            {
                WhcaWindowK = (int)(_numWhcaK?.Value ?? 18),
                EcbsSuboptimality = (double)(_numEcbsW?.Value ?? 1.30m),
                TimeoutMilliseconds = 4000
            });
            _skiaCanvas?.Invalidate();
        }

        private void HandleStopMultiNavigation()
        {
            // 停止多机协同导航。
            _uiController.StopMultiNavigation();
            _skiaCanvas?.Invalidate();
        }

        private void OnNumSpeedValueChanged(object sender, EventArgs e)
        {
            // 同步线速度输入和机器人配置。
            float speed = (float)_numSpeed.Value;
            _uiController.AdjustRobotConfig(config => config.MaxLinearSpeed = speed);
            int value = Math.Clamp((int)Math.Round(speed * 100f), _trackSpeed.Minimum, _trackSpeed.Maximum);
            if (_trackSpeed.Value != value) _trackSpeed.Value = value;
        }

        private void OnTrackSpeedScroll(object sender, EventArgs e)
        {
            // 将线速度滑块同步到数值输入。
            decimal value = _trackSpeed.Value / 100m;
            if (_numSpeed.Value != value) _numSpeed.Value = value;
        }

        private void OnNumAccelValueChanged(object sender, EventArgs e)
        {
            // 同步线加速度输入和机器人配置。
            float acceleration = (float)_numAccel.Value;
            _uiController.AdjustRobotConfig(config => config.LinearAcceleration = acceleration);
            int value = Math.Clamp((int)Math.Round(acceleration * 100f), _trackAccel.Minimum, _trackAccel.Maximum);
            if (_trackAccel.Value != value) _trackAccel.Value = value;
        }

        private void OnTrackAccelScroll(object sender, EventArgs e)
        {
            // 将线加速度滑块同步到数值输入。
            decimal value = _trackAccel.Value / 100m;
            if (_numAccel.Value != value) _numAccel.Value = value;
        }

        private void OnNumTurnSpeedValueChanged(object sender, EventArgs e)
        {
            // 将角速度输入转换为弧度后更新配置。
            _uiController.AdjustRobotConfig(config => config.TurnSpeed = (float)_numTurnSpeed.Value * (float)Math.PI / 180f);
        }

        private void OnNumTurnAccelValueChanged(object sender, EventArgs e)
        {
            // 将角加速度输入转换为弧度后更新配置。
            _uiController.AdjustRobotConfig(config => config.AngularAcceleration = (float)_numTurnAccel.Value * (float)Math.PI / 180f);
        }

        private void HandleResetParams()
        {
            // 恢复控制面板的默认动力学参数。
            _numSpeed.Value = 1.50m;
            _numAccel.Value = 1.50m;
            _numTurnSpeed.Value = 180m;
            _numTurnAccel.Value = 360m;
        }

        private void OnAlgorithmSelectedIndexChanged(object sender, EventArgs e)
        {
            // 将单机算法控件选择转换为规划器实例。
            _uiController.SelectSingleRobotAlgorithm(_cmbAlgorithm?.SelectedIndex == 1 ? new DijkstraPlanner() : new AStarPlanner());
            _skiaCanvas?.Invalidate();
        }

        public void SetSelectedTarget(Point target)
        {
            // 向协调器转发外部设置的单机目标。
            // target: 要设定的网格目标。
            _uiController.SetSelectedTarget(target);
            _skiaCanvas?.Invalidate();
        }

        private void HandleStartNavigation()
        {
            // 启动单机目标导航。
            _uiController.StartSingleNavigation();
            _skiaCanvas?.Invalidate();
        }

        private void HandleCancelNavigation()
        {
            // 取消当前单机导航。
            _uiController.CancelSingleNavigation();
            _skiaCanvas?.Invalidate();
        }

        private void SetManualForward(bool active) => SetManualDrive(ManualDriveAction.Forward, active);
        private void SetManualTurnLeft(bool active) => SetManualDrive(ManualDriveAction.TurnLeft, active);
        private void SetManualTurnRight(bool active) => SetManualDrive(ManualDriveAction.TurnRight, active);

        private void SetManualDrive(ManualDriveAction action, bool active)
        {
            // 向协调器转发手动驾驶输入。
            // action: 手动动作；active: 输入是否按下。
            _uiController.SetManualDrive(action, active);
            _skiaCanvas?.Invalidate();
        }

        private void HandleResetPosition()
        {
            // 复位首台机器人到地图初始位置。
            _uiController.ResetPrimaryRobotPosition();
            _skiaCanvas?.Invalidate();
        }

        private void OnCanvasMouseDown(object sender, MouseEventArgs e)
        {
            // 按优先级将鼠标按下转发给 HUD、工具栏和视口。
            _skiaCanvas?.Focus();
            if (_viewport.HandleMouseDown(e.Location, e.Button, out bool hudClicked))
            {
                if (hudClicked) _skiaCanvas?.Invalidate();
                return;
            }
        }

        private void OnCanvasMouseMove(object sender, MouseEventArgs e)
        {
            // 将鼠标移动转发给工具栏和视口。
            if (_viewport.HandleMouseMove(e.Location)) _skiaCanvas?.Invalidate();
        }

        private void OnCanvasMouseUp(object sender, MouseEventArgs e)
        {
            // 将鼠标抬起转发给工具栏、视口或网格交互。
            bool panEnded = _viewport.HandleMouseUp(e.Location, out bool isClick);
            if (panEnded) _skiaCanvas?.Invalidate();
            if (!isClick || _app.CurrentMap == null) return;
            if (_viewport.ScreenToGrid(e.Location, _app.CurrentMap.Width, _app.CurrentMap.Height, out Point clickedPoint))
            {
                _uiController.HandleGridClick(clickedPoint);
                UpdateManualControlButtons();
                _skiaCanvas?.Invalidate();
            }
        }

        private void OnCanvasMouseWheel(object sender, MouseEventArgs e)
        {
            // 以鼠标位置为锚点缩放视口。
            if (_viewport.HandleMouseWheel(e.Location, e.Delta)) _skiaCanvas?.Invalidate();
        }

        protected override void OnKeyDown(KeyEventArgs e)
        {
            // 处理持续手动驾驶和单机复位快捷键。
            base.OnKeyDown(e);
            if (e.KeyCode is Keys.W or Keys.Up) SetManualForward(true);
            else if (e.KeyCode is Keys.A or Keys.Left) SetManualTurnLeft(true);
            else if (e.KeyCode is Keys.D or Keys.Right) SetManualTurnRight(true);
            else if (e.KeyCode == Keys.Space && _uiController.CurrentMode == SimulationMode.SingleRobot) HandleResetPosition();
        }

        protected override void OnKeyUp(KeyEventArgs e)
        {
            // 释放手动驾驶快捷键。
            base.OnKeyUp(e);
            if (e.KeyCode is Keys.W or Keys.Up) SetManualForward(false);
            else if (e.KeyCode is Keys.A or Keys.Left) SetManualTurnLeft(false);
            else if (e.KeyCode is Keys.D or Keys.Right) SetManualTurnRight(false);
        }

        protected override void OnDeactivate(EventArgs e)
        {
            // 窗口失焦时释放全部手动驾驶状态。
            base.OnDeactivate(e);
            SetManualForward(false);
            SetManualTurnLeft(false);
            SetManualTurnRight(false);
        }

        protected override bool ProcessCmdKey(ref Message msg, Keys keyData)
        {
            // 处理全局仿真控制快捷键。
            if (keyData == Keys.S) { _uiController.StepEngine(); return true; }
            if (keyData == Keys.R) { _uiController.ResetEngine(); return true; }
            if (keyData == Keys.T) { _uiController.CreateRandomTask(); return true; }
            return base.ProcessCmdKey(ref msg, keyData);
        }
    }
}
