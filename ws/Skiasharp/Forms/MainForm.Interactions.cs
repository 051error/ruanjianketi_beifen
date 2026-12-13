using System;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Windows.Forms;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Tasks;
using WarehouseGridSimulation.Skia.Rendering;

namespace WarehouseGridSimulation.Skia.Forms
{
    public sealed partial class MainForm
    {
        private bool _chkShowPathChecked = true;
        private bool _chkShowTargetLinesChecked = false;

        private void HandleLoadMap()
        {
            // 选择、确认并加载新的地图 JSON 文件。
            string defaultMapsDir = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "maps");
            if (!Directory.Exists(defaultMapsDir))
            {
                var dir = new DirectoryInfo(AppDomain.CurrentDomain.BaseDirectory);
                for (int i = 0; i < 6 && dir != null; i++)
                {
                    string candidate = Path.Combine(dir.FullName, "maps");
                    if (Directory.Exists(candidate)) { defaultMapsDir = candidate; break; }
                    string candWs = Path.Combine(dir.FullName, "Skiasharp", "maps");
                    if (Directory.Exists(candWs)) { defaultMapsDir = candWs; break; }
                    dir = dir.Parent;
                }
            }

            using var dialog = new OpenFileDialog
            {
                Filter = "地图文件 (*.json)|*.json|所有文件 (*.*)|*.*",
                Title = "选择地图 JSON 文件",
                InitialDirectory = Directory.Exists(defaultMapsDir) ? defaultMapsDir : AppDomain.CurrentDomain.BaseDirectory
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
                int robotCount = GetSelectedRobotCount();
                string mapName = Path.GetFileNameWithoutExtension(dialog.FileName);
                _uiController.LoadMapFromJson(File.ReadAllText(dialog.FileName), robotCount, mapName);
                UpdateModeControlsLayout();
                UpdateManualControlButtons();
                UpdateSortingManualControlButtons();
                _renderer?.ResetSmoothPoses();
                if (_numSortingLoadingTime != null && _numSortingUnloadingTime != null)
                {
                    _uiController.SetSortingStationDurations((float)_numSortingLoadingTime.Value, (float)_numSortingUnloadingTime.Value);
                }
                if (_uiController.CurrentMode == SimulationMode.Sorting)
                {
                    UpdateRobotStatusList(true);
                }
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
                MessageBox.Show(this, "请先在地图或状态列表中选中一台机器人。", "提示", MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }
            _uiController.EnterManualOverride();
            UpdateManualControlButtons();
            UpdateSortingManualControlButtons();
            _skiaCanvas?.Invalidate();
        }

        private void HandleExitManualControl()
        {
            // 退出人工接管并要求后续重新进行 MAPF 规划。
            _uiController.ExitManualOverride();
            UpdateManualControlButtons();
            UpdateSortingManualControlButtons();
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

        private void UpdateSortingManualControlButtons()
        {
            // 根据选中和人工接管状态更新分拣模式专属手动控制及删除按钮。
            if (_btnSortingConfirmManual != null) _btnSortingConfirmManual.Enabled = _uiController.CanEnterManualOverride;
            if (_btnSortingExitManual != null)
            {
                _btnSortingExitManual.Enabled = _uiController.CanExitManualOverride && !_uiController.IsManualExitAwaitingConfirmation;
                _btnSortingExitManual.Text = _uiController.IsManualExitAwaitingConfirmation ? "归正至确认格..." : "退出手动控制";
            }
            if (_btnDeleteRobot != null)
            {
                _btnDeleteRobot.Enabled = _uiController.SelectedRobotId.HasValue;
            }
            UpdateSortingNavigationButtons();
        }

        private void UpdateSortingNavigationButtons()
        {
            // 根据是否处于暂停状态更新分拣模式停止/继续按钮外观与文本。
            if (_btnStopSorting == null) return;
            if (_uiController.IsNavigationPaused)
            {
                _btnStopSorting.Text = "▶ 继续分拣";
                _btnStopSorting.BackColor = Color.FromArgb(230, 245, 255);
                _btnStopSorting.ForeColor = Color.FromArgb(0, 100, 200);
                _btnStopSorting.FlatAppearance.BorderColor = Color.FromArgb(140, 190, 240);
            }
            else
            {
                _btnStopSorting.Text = "⏹ 停止分拣";
                _btnStopSorting.BackColor = Color.FromArgb(250, 245, 240);
                _btnStopSorting.ForeColor = Color.FromArgb(180, 80, 0);
                _btnStopSorting.FlatAppearance.BorderColor = Color.FromArgb(220, 180, 140);
            }
        }

        private void OnModeSelectedIndexChanged(object sender, EventArgs e)
        {
            // 切换右侧面板选择的仿真模式。
            SimulationMode mode = _cmbMode.SelectedIndex switch
            {
                1 => SimulationMode.MultiRobot,
                2 => SimulationMode.Sorting,
                _ => SimulationMode.SingleRobot
            };
            _uiController.SelectMode(mode, GetSelectedRobotCount());
            UpdateModeControlsLayout();
            UpdateManualControlButtons();
            UpdateSortingManualControlButtons();
            if (mode == SimulationMode.Sorting)
            {
                UpdateRobotStatusList(true);
            }
            _skiaCanvas?.Invalidate();
        }

        private void OnMultiAlgorithmSelectedIndexChanged(object sender, EventArgs e)
        {
            // 更新多机算法专属参数区域。
            UpdateMultiAlgoParamsVisibility();
            _skiaCanvas?.Invalidate();
        }

        private void OnSortingAlgorithmSelectedIndexChanged(object sender, EventArgs e)
        {
            // 更新分拣算法专属参数区域。
            UpdateSortingAlgoParamsVisibility();
            _skiaCanvas?.Invalidate();
        }

        private bool _isUpdatingRobotCountDropdown;

        private void OnSortingRobotCountSelectedIndexChanged(object sender, EventArgs e)
        {
            if (_isUpdatingRobotCountDropdown) return;
            if (_cmbSortingRobotCount?.SelectedItem is int count)
            {
                _isUpdatingRobotCountDropdown = true;
                if (_cmbRobotCount != null && _cmbRobotCount.SelectedItem is int c && c != count)
                {
                    _cmbRobotCount.SelectedItem = count;
                }
                _isUpdatingRobotCountDropdown = false;

                _uiController.ChangeRobotCount(count);
                UpdateRobotStatusList(true);
                UpdateSortingManualControlButtons();
                _skiaCanvas?.Invalidate();
            }
        }

        private void SyncRobotCountDropdowns(int currentCount)
        {
            _isUpdatingRobotCountDropdown = true;
            if (_cmbSortingRobotCount != null)
            {
                if (_cmbSortingRobotCount.Items.Contains(currentCount))
                {
                    _cmbSortingRobotCount.SelectedItem = currentCount;
                }
                else
                {
                    _cmbSortingRobotCount.SelectedIndex = -1;
                }
            }
            if (_cmbRobotCount != null)
            {
                if (_cmbRobotCount.Items.Contains(currentCount))
                {
                    _cmbRobotCount.SelectedItem = currentCount;
                }
                else
                {
                    _cmbRobotCount.SelectedIndex = -1;
                }
            }
            _isUpdatingRobotCountDropdown = false;
        }

        private void HandleSortingRandomizeRobots()
        {
            // 随机生成分拣机群与对角目标点。
            int currentCount = GetSelectedRobotCount();
            _uiController.RandomizeMultiRobotFleet(currentCount);
            UpdateRobotStatusList(true);
            UpdateSortingManualControlButtons();
            _skiaCanvas?.Invalidate();
        }

        private void HandleStartSortingNavigation()
        {
            if (_uiController.IsNavigationPaused)
            {
                // 若处于暂停分拣状态，点击启动按钮直接恢复按原规划路线继续执行分拣任务
                _uiController.ResumeMultiNavigation();
                UpdateSortingNavigationButtons();
                _skiaCanvas?.Invalidate();
                return;
            }

            // 启动分拣机群协同导航调度。
            var planner = _cmbSortingAlgorithm?.SelectedItem as IMultiAgentPathPlanner ?? MultiAgentPlannerRegistry.Default;
            _uiController.StartSortingNavigation(planner, new MultiAgentPlanOptions
            {
                WhcaWindowK = (int)(_numSortingWhcaK?.Value ?? 18),
                EcbsSuboptimality = (double)(_numSortingEcbsW?.Value ?? 1.30m),
                TimeoutMilliseconds = 4000
            });
            UpdateSortingNavigationButtons();
            _skiaCanvas?.Invalidate();
        }

        private void HandleStopSortingNavigation()
        {
            if (_uiController.IsNavigationPaused)
            {
                // 再次点击“继续分拣”按钮：所有机器人按之前规划的路径继续进行分拣任务
                _uiController.ResumeMultiNavigation();
            }
            else
            {
                // 按下“停止分拣”按钮：所有机器人暂停运动，下发制动信号 (按最大减速度减速)，不清除任何资源
                _uiController.PauseMultiNavigation();
            }
            UpdateSortingNavigationButtons();
            _skiaCanvas?.Invalidate();
        }

        private void HandleGenerateSortingTask()
        {
            // 随机生成并向任务池派发一条分拣任务。
            var map = _app.CurrentMap;
            if (map == null) return;
            var picks = map.PickStations.ToList();
            var drops = map.DropStations.ToList();
            if (picks.Count == 0 || drops.Count == 0) return;

            var random = new Random();
            var pick = picks[random.Next(picks.Count)];
            var drop = drops[random.Next(drops.Count)];
            var cargo = (CargoType)random.Next(0, 5);
            string skuCode = $"SKU-{(char)('A' + random.Next(0, 26))}-{random.Next(100, 999)}";
            int priority = random.Next(1, 4);

            _uiController.SortingTaskManager.Enqueue(pick, drop, cargo, skuCode, priority, _app.Engine?.SimulationTime ?? 0.0);

            // 若尚未启动分拣协同，自动触发启动分拣推进
            if (!_uiController.IsMultiNavigating || _uiController.IsNavigationPaused)
            {
                HandleStartSortingNavigation();
            }

            // 自动切到任务看板页并强制刷新，方便操作员即刻观察任务状态
            if (_tabSortingBottom != null && _tabSortingTasks != null)
            {
                _tabSortingBottom.SelectedTab = _tabSortingTasks;
            }
            UpdateSortingTaskList(true);
        }

        private void HandleClearCompletedSortingTasks()
        {
            // 清理已结束的分拣任务并刷新任务看板。
            _uiController.SortingTaskManager?.ClearCompleted();
            UpdateSortingTaskList(true);
        }

        private void HandleAddRobot()
        {
            // 动态向分拣系统添加一台机器人。
            int? newId = _uiController.AddRobot();
            if (newId.HasValue)
            {
                _uiController.SelectRobot(newId.Value);
                SyncRobotCountDropdowns(_app.Robots.Count);
                UpdateRobotStatusList(true);
                UpdateSortingManualControlButtons();
                _skiaCanvas?.Invalidate();
            }
            else
            {
                MessageBox.Show(this, "未能找到空闲非障碍栅格以添加新机器人！", "添加失败", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            }
        }

        private void HandleDeleteRobot()
        {
            // 从分拣系统中删除当前选中的机器人。
            int? selId = _uiController.SelectedRobotId;
            if (!selId.HasValue)
            {
                MessageBox.Show(this, "请先在机器人状态列表中选中要删除的机器人！", "提示", MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }
            var confirm = MessageBox.Show(this, $"确认从当前分拣机群中删除机器人 #{selId.Value} 吗？", "确认删除机器人", MessageBoxButtons.YesNo, MessageBoxIcon.Question);
            if (confirm == DialogResult.Yes)
            {
                _uiController.DeleteRobot(selId.Value);
                SyncRobotCountDropdowns(_app.Robots.Count);
                UpdateRobotStatusList(true);
                UpdateSortingManualControlButtons();
                _skiaCanvas?.Invalidate();
            }
        }

        private void OnGridRobotStatusSelectionChanged(object sender, EventArgs e)
        {
            // 列表选中项改变时将选中小车通知控制器，并触发状态监测 HUD 刷新。
            if (_isUpdatingGridSelection) return;
            if (_gridRobotStatus != null && _gridRobotStatus.SelectedRows.Count > 0)
            {
                var row = _gridRobotStatus.SelectedRows[0];
                if (row.Tag is int robotId)
                {
                    _uiController.SelectRobot(robotId);
                    UpdateManualControlButtons();
                    UpdateSortingManualControlButtons();
                    _skiaCanvas?.Invalidate();
                    return;
                }
            }
            _uiController.SelectRobot(null);
            UpdateManualControlButtons();
            UpdateSortingManualControlButtons();
            _skiaCanvas?.Invalidate();
        }

        private void OnNumSortingSpeedValueChanged(object sender, EventArgs e)
        {
            float speed = (float)_numSortingSpeed.Value;
            _uiController.AdjustRobotConfig(config => config.MaxLinearSpeed = speed);
            int value = Math.Clamp((int)Math.Round(speed * 100f), _trackSortingSpeed.Minimum, _trackSortingSpeed.Maximum);
            if (_trackSortingSpeed.Value != value) _trackSortingSpeed.Value = value;
            if (_numSpeed != null && _numSpeed.Value != _numSortingSpeed.Value) _numSpeed.Value = _numSortingSpeed.Value;
        }

        private void OnTrackSortingSpeedScroll(object sender, EventArgs e)
        {
            decimal value = _trackSortingSpeed.Value / 100m;
            if (_numSortingSpeed.Value != value) _numSortingSpeed.Value = value;
        }

        private void OnNumSortingAccelValueChanged(object sender, EventArgs e)
        {
            float acceleration = (float)_numSortingAccel.Value;
            _uiController.AdjustRobotConfig(config => config.LinearAcceleration = acceleration);
            int value = Math.Clamp((int)Math.Round(acceleration * 100f), _trackSortingAccel.Minimum, _trackSortingAccel.Maximum);
            if (_trackSortingAccel.Value != value) _trackSortingAccel.Value = value;
            if (_numAccel != null && _numAccel.Value != _numSortingAccel.Value) _numAccel.Value = _numSortingAccel.Value;
        }

        private void OnTrackSortingAccelScroll(object sender, EventArgs e)
        {
            decimal value = _trackSortingAccel.Value / 100m;
            if (_numSortingAccel.Value != value) _numSortingAccel.Value = value;
        }

        private void OnNumSortingTurnSpeedValueChanged(object sender, EventArgs e)
        {
            float val = (float)_numSortingTurnSpeed.Value;
            _uiController.AdjustRobotConfig(config => config.TurnSpeed = val * (float)Math.PI / 180f);
            if (_trackSortingTurnSpeed != null)
            {
                int intVal = Math.Clamp((int)Math.Round(val), _trackSortingTurnSpeed.Minimum, _trackSortingTurnSpeed.Maximum);
                if (_trackSortingTurnSpeed.Value != intVal) _trackSortingTurnSpeed.Value = intVal;
            }
            if (_numTurnSpeed != null && _numTurnSpeed.Value != _numSortingTurnSpeed.Value) _numTurnSpeed.Value = _numSortingTurnSpeed.Value;
        }

        private void OnTrackSortingTurnSpeedScroll(object sender, EventArgs e)
        {
            if (_numSortingTurnSpeed != null && _trackSortingTurnSpeed != null)
            {
                if (_numSortingTurnSpeed.Value != _trackSortingTurnSpeed.Value)
                {
                    _numSortingTurnSpeed.Value = _trackSortingTurnSpeed.Value;
                }
            }
        }

        private void OnNumSortingTurnAccelValueChanged(object sender, EventArgs e)
        {
            float val = (float)_numSortingTurnAccel.Value;
            _uiController.AdjustRobotConfig(config => config.AngularAcceleration = val * (float)Math.PI / 180f);
            if (_trackSortingTurnAccel != null)
            {
                int intVal = Math.Clamp((int)Math.Round(val), _trackSortingTurnAccel.Minimum, _trackSortingTurnAccel.Maximum);
                if (_trackSortingTurnAccel.Value != intVal) _trackSortingTurnAccel.Value = intVal;
            }
            if (_numTurnAccel != null && _numTurnAccel.Value != _numSortingTurnAccel.Value) _numTurnAccel.Value = _numSortingTurnAccel.Value;
        }

        private void OnTrackSortingTurnAccelScroll(object sender, EventArgs e)
        {
            if (_numSortingTurnAccel != null && _trackSortingTurnAccel != null)
            {
                if (_numSortingTurnAccel.Value != _trackSortingTurnAccel.Value)
                {
                    _numSortingTurnAccel.Value = _trackSortingTurnAccel.Value;
                }
            }
        }

        private void HandleSortingResetLinearParams()
        {
            if (_numSortingSpeed != null) _numSortingSpeed.Value = 1.50m;
            if (_numSortingAccel != null) _numSortingAccel.Value = 1.50m;
            if (_numSpeed != null) _numSpeed.Value = 1.50m;
            if (_numAccel != null) _numAccel.Value = 1.50m;
        }

        private void HandleSortingResetAngularParams()
        {
            if (_numSortingTurnSpeed != null) _numSortingTurnSpeed.Value = 180m;
            if (_numSortingTurnAccel != null) _numSortingTurnAccel.Value = 360m;
            if (_numTurnSpeed != null) _numTurnSpeed.Value = 180m;
            if (_numTurnAccel != null) _numTurnAccel.Value = 360m;
        }

        private void HandleSortingResetParams()
        {
            HandleSortingResetLinearParams();
            HandleSortingResetAngularParams();
            HandleResetParams();
        }

        private void OnRobotCountSelectedIndexChanged(object sender, EventArgs e)
        {
            if (_isUpdatingRobotCountDropdown) return;
            int count = GetSelectedRobotCount();
            _isUpdatingRobotCountDropdown = true;
            if (_cmbSortingRobotCount != null && _cmbSortingRobotCount.SelectedItem is int sc && sc != count)
            {
                _cmbSortingRobotCount.SelectedItem = count;
            }
            _isUpdatingRobotCountDropdown = false;

            _uiController.ChangeRobotCount(count);
            _skiaCanvas?.Invalidate();
        }

        private int GetSelectedRobotCount()
        {
            // 返回当前选择的机器人数量。
            if (_uiController?.CurrentMode == SimulationMode.Sorting && _cmbSortingRobotCount?.SelectedItem is int sortingCount)
            {
                return sortingCount;
            }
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

        private void OnSortingSimulationSpeedSelectedIndexChanged(object sender, EventArgs e)
        {
            // 将分拣模式倍率选择同步至全局仿真时钟和渲染刷新频率。
            float multiplier = _cmbSortingSimulationSpeed?.SelectedIndex switch
            {
                1 => 2f,
                2 => 5f,
                _ => 1f
            };
            _uiController.SetSimulationSpeedMultiplier(multiplier);
            if (_cmbSimulationSpeed != null && _cmbSimulationSpeed.SelectedIndex != _cmbSortingSimulationSpeed.SelectedIndex)
            {
                _cmbSimulationSpeed.SelectedIndex = _cmbSortingSimulationSpeed.SelectedIndex;
            }
        }

        private void OnSimulationTimeDispatchChanged(object sender, EventArgs e)
        {
            // 将分拣容量实验的仿真时钟投放设置同步至应用门面。
            bool enabled = _chkSimulationTimeDispatch?.Checked ?? false;
            double interval = (double)(_numSimulationTimeDispatchInterval?.Value ?? 2.5m);
            _app.SetSimulationTimeDispatch(enabled, interval);
        }

        private void OnSimulationSpeedSelectedIndexChanged(object sender, EventArgs e)
        {
            // 将倍率选择写入仿真引擎并同步渲染刷新上限。
            float multiplier = _cmbSimulationSpeed?.SelectedIndex switch
            {
                1 => 2f,
                2 => 5f,
                _ => 1f
            };
            _uiController.SetSimulationSpeedMultiplier(multiplier);
            if (_cmbSortingSimulationSpeed != null && _cmbSortingSimulationSpeed.SelectedIndex != _cmbSimulationSpeed.SelectedIndex)
            {
                _cmbSortingSimulationSpeed.SelectedIndex = _cmbSimulationSpeed.SelectedIndex;
            }
            _renderTimer.Interval = multiplier switch
            {
                2f => 33,
                5f => 50,
                _ => 16
            };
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
                UpdateSortingManualControlButtons();
                if (_uiController.CurrentMode == SimulationMode.Sorting)
                {
                    UpdateRobotStatusList(true);
                }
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

        private void OnSortingStationDurationsChanged(object sender, EventArgs e)
        {
            // 响应用户修改上货/卸货等待时长输入并热同步到分拣任务管理器。
            if (_numSortingLoadingTime == null || _numSortingUnloadingTime == null) return;
            float loading = (float)_numSortingLoadingTime.Value;
            float unloading = (float)_numSortingUnloadingTime.Value;
            _uiController.SetSortingStationDurations(loading, unloading);
        }
    }
}
