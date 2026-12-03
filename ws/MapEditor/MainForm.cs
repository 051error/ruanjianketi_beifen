using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Windows.Forms;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;

namespace WarehouseGridSimulation.MapEditor
{
    /// <summary>
    /// 仓储栅格地图编辑器主窗口。
    /// </summary>
    public class MainForm : Form
    {
        private readonly EditorModel _model = new EditorModel();
        private MapCanvasControl _canvas;

        // 菜单与工具项
        private ToolStripMenuItem _menuUndo;
        private ToolStripMenuItem _menuRedo;
        private ToolStripButton _btnUndo;
        private ToolStripButton _btnRedo;

        // 左侧控件
        private RadioButton _rbObstacle;
        private RadioButton _rbPick;
        private RadioButton _rbDrop;
        private RadioButton _rbWaiting;
        private RadioButton _rbRobot;
        private RadioButton _rbEraser;
        private ComboBox _cbRobotOrientation;

        private TextBox _tbMapName;
        private NumericUpDown _numWidth;
        private NumericUpDown _numHeight;
        private NumericUpDown _numCellSize;

        // 状态栏
        private ToolStripStatusLabel _lblCoords;
        private ToolStripStatusLabel _lblZoom;
        private ToolStripStatusLabel _lblStats;
        private ToolStripStatusLabel _lblFilePath;

        public MainForm()
        {
            // 初始化主窗体界面元素与事件监听。
            InitializeComponent();
            _canvas.BindModel(_model);
            _model.MapChanged += OnMapChanged;
            _model.HistoryChanged += OnHistoryChanged;
            UpdateUiFromModel();
        }

        private void InitializeComponent()
        {
            // 构建编辑器窗体的菜单栏、工具栏、左侧属性控制区、中心画布与状态栏。
            Text = "仓储网格地图编辑器 - Warehouse Map Editor";
            Width = 1200;
            Height = 800;
            StartPosition = FormStartPosition.CenterScreen;
            Font = new Font("Microsoft YaHei UI", 9f);
            KeyPreview = true;

            var mainContainer = new ToolStripContainer { Dock = DockStyle.Fill };

            // 1. 菜单栏
            var menuStrip = new MenuStrip();
            var menuFile = new ToolStripMenuItem("文件(&F)");
            menuFile.DropDownItems.Add(new ToolStripMenuItem("新建地图(&N)", null, (s, e) => ActionNewMap(), Keys.Control | Keys.N));
            menuFile.DropDownItems.Add(new ToolStripMenuItem("打开地图(&O)...", null, (s, e) => ActionOpenMap(), Keys.Control | Keys.O));
            menuFile.DropDownItems.Add(new ToolStripSeparator());
            menuFile.DropDownItems.Add(new ToolStripMenuItem("保存(&S)", null, (s, e) => ActionSaveMap(false), Keys.Control | Keys.S));
            menuFile.DropDownItems.Add(new ToolStripMenuItem("另存为(&A)...", null, (s, e) => ActionSaveMap(true)));
            menuFile.DropDownItems.Add(new ToolStripSeparator());
            menuFile.DropDownItems.Add(new ToolStripMenuItem("打开地图目录(&D)", null, (s, e) => ActionOpenMapsFolder()));
            menuFile.DropDownItems.Add(new ToolStripSeparator());
            menuFile.DropDownItems.Add(new ToolStripMenuItem("退出(&X)", null, (s, e) => Close()));

            var menuEdit = new ToolStripMenuItem("编辑(&E)");
            _menuUndo = new ToolStripMenuItem("撤销(&U)", null, (s, e) => _model.Undo(), Keys.Control | Keys.Z);
            _menuRedo = new ToolStripMenuItem("重做(&R)", null, (s, e) => _model.Redo(), Keys.Control | Keys.Y);
            menuEdit.DropDownItems.Add(_menuUndo);
            menuEdit.DropDownItems.Add(_menuRedo);
            menuEdit.DropDownItems.Add(new ToolStripSeparator());
            menuEdit.DropDownItems.Add(new ToolStripMenuItem("清空内容(&C)", null, (s, e) => ActionClearContent()));

            var menuView = new ToolStripMenuItem("视图(&V)");
            menuView.DropDownItems.Add(new ToolStripMenuItem("适应窗口(&F)", null, (s, e) => _canvas.ResetView()) { ShortcutKeyDisplayString = "F" });
            menuView.DropDownItems.Add(new ToolStripMenuItem("放大(&+)", null, (s, e) => _canvas.Zoom += 0.2f) { ShortcutKeyDisplayString = "Ctrl++" });
            menuView.DropDownItems.Add(new ToolStripMenuItem("缩小(&-)", null, (s, e) => _canvas.Zoom -= 0.2f) { ShortcutKeyDisplayString = "Ctrl+-" });

            var menuTools = new ToolStripMenuItem("工具(&T)");
            menuTools.DropDownItems.Add(new ToolStripMenuItem("校验当前地图(&V)", null, (s, e) => ActionValidateMap()));

            menuStrip.Items.AddRange(new ToolStripItem[] { menuFile, menuEdit, menuView, menuTools });

            // 2. 工具栏
            var toolStrip = new ToolStrip();
            toolStrip.Items.Add(new ToolStripButton("新建", null, (s, e) => ActionNewMap()));
            toolStrip.Items.Add(new ToolStripButton("打开", null, (s, e) => ActionOpenMap()));
            toolStrip.Items.Add(new ToolStripButton("保存", null, (s, e) => ActionSaveMap(false)));
            toolStrip.Items.Add(new ToolStripSeparator());
            _btnUndo = new ToolStripButton("撤销", null, (s, e) => _model.Undo()) { Enabled = false };
            _btnRedo = new ToolStripButton("重做", null, (s, e) => _model.Redo()) { Enabled = false };
            toolStrip.Items.Add(_btnUndo);
            toolStrip.Items.Add(_btnRedo);
            toolStrip.Items.Add(new ToolStripSeparator());
            toolStrip.Items.Add(new ToolStripButton("适应居中", null, (s, e) => _canvas.ResetView()));
            toolStrip.Items.Add(new ToolStripButton("校验地图", null, (s, e) => ActionValidateMap()));
            toolStrip.Items.Add(new ToolStripSeparator());
            toolStrip.Items.Add(new ToolStripButton("打开 maps 目录", null, (s, e) => ActionOpenMapsFolder()));

            // 3. 底部状态栏
            var statusStrip = new StatusStrip();
            _lblCoords = new ToolStripStatusLabel("栅格: -") { Width = 140, TextAlign = ContentAlignment.MiddleLeft };
            _lblZoom = new ToolStripStatusLabel("缩放: 100%") { Width = 100 };
            _lblStats = new ToolStripStatusLabel("统计信息...") { Spring = true, TextAlign = ContentAlignment.MiddleLeft };
            _lblFilePath = new ToolStripStatusLabel("未保存") { Width = 300, TextAlign = ContentAlignment.MiddleRight };
            statusStrip.Items.AddRange(new ToolStripItem[] { _lblCoords, _lblZoom, _lblStats, _lblFilePath });

            // 4. 左侧面板与中间画布
            var splitContainer = new SplitContainer
            {
                Dock = DockStyle.Fill,
                FixedPanel = FixedPanel.Panel1,
                SplitterDistance = 270,
                IsSplitterFixed = false
            };

            var leftPanel = CreateLeftControlPanel();
            _canvas = new MapCanvasControl { Dock = DockStyle.Fill };
            _canvas.HoverGridChanged += OnCanvasHoverGridChanged;

            splitContainer.Panel1.Controls.Add(leftPanel);
            splitContainer.Panel2.Controls.Add(_canvas);

            mainContainer.TopToolStripPanel.Controls.Add(toolStrip);
            mainContainer.TopToolStripPanel.Controls.Add(menuStrip);
            mainContainer.BottomToolStripPanel.Controls.Add(statusStrip);
            mainContainer.ContentPanel.Controls.Add(splitContainer);

            Controls.Add(mainContainer);
            MainMenuStrip = menuStrip;
        }

        private Control CreateLeftControlPanel()
        {
            // 创建并组装左侧绘制工具箱与地图属性面板。
            var panel = new Panel
            {
                Dock = DockStyle.Fill,
                AutoScroll = true,
                Padding = new Padding(10),
                BackColor = Color.FromArgb(250, 252, 255)
            };

            int curY = 10;

            // 工具选择 GroupBox
            var gbTools = new GroupBox
            {
                Text = "栅格类型选择 (点击/拖拽绘制)",
                Location = new Point(10, curY),
                Size = new Size(245, 230)
            };

            _rbObstacle = new RadioButton { Text = "1. 货架/障碍物 (Obstacle)", Location = new Point(15, 25), AutoSize = true, Checked = true };
            _rbPick = new RadioButton { Text = "2. 上货区 (Pick Station)", Location = new Point(15, 55), AutoSize = true, ForeColor = Color.FromArgb(39, 174, 96) };
            _rbDrop = new RadioButton { Text = "3. 卸货区 (Drop Station)", Location = new Point(15, 85), AutoSize = true, ForeColor = Color.FromArgb(211, 84, 0) };
            _rbWaiting = new RadioButton { Text = "4. 等待区 (Waiting Station)", Location = new Point(15, 115), AutoSize = true, ForeColor = Color.FromArgb(41, 128, 185) };
            _rbRobot = new RadioButton { Text = "5. 初始机器人 (Initial Robot)", Location = new Point(15, 145), AutoSize = true, ForeColor = Color.FromArgb(183, 149, 11) };
            _rbEraser = new RadioButton { Text = "6. 橡皮擦 / 右键清空", Location = new Point(15, 175), AutoSize = true };

            EventHandler onBrushChanged = (s, e) =>
            {
                if (_rbObstacle.Checked) _model.CurrentBrush = BrushType.Obstacle;
                else if (_rbPick.Checked) _model.CurrentBrush = BrushType.PickStation;
                else if (_rbDrop.Checked) _model.CurrentBrush = BrushType.DropStation;
                else if (_rbWaiting.Checked) _model.CurrentBrush = BrushType.WaitingStation;
                else if (_rbRobot.Checked) _model.CurrentBrush = BrushType.Robot;
                else if (_rbEraser.Checked) _model.CurrentBrush = BrushType.Eraser;
            };

            _rbObstacle.CheckedChanged += onBrushChanged;
            _rbPick.CheckedChanged += onBrushChanged;
            _rbDrop.CheckedChanged += onBrushChanged;
            _rbWaiting.CheckedChanged += onBrushChanged;
            _rbRobot.CheckedChanged += onBrushChanged;
            _rbEraser.CheckedChanged += onBrushChanged;

            gbTools.Controls.AddRange(new Control[] { _rbObstacle, _rbPick, _rbDrop, _rbWaiting, _rbRobot, _rbEraser });
            panel.Controls.Add(gbTools);
            curY += 240;

            // 机器人朝向配置
            var gbRobotCfg = new GroupBox
            {
                Text = "机器人放置朝向",
                Location = new Point(10, curY),
                Size = new Size(245, 65)
            };
            var lblOri = new Label { Text = "初始朝向:", Location = new Point(15, 25), AutoSize = true };
            _cbRobotOrientation = new ComboBox
            {
                Location = new Point(90, 22),
                Width = 135,
                DropDownStyle = ComboBoxStyle.DropDownList
            };
            _cbRobotOrientation.Items.AddRange(new object[] { "Up", "Right", "Down", "Left" });
            _cbRobotOrientation.SelectedIndex = 0;
            _cbRobotOrientation.SelectedIndexChanged += (s, e) =>
            {
                _model.RobotOrientation = _cbRobotOrientation.SelectedItem?.ToString() ?? "Up";
            };
            gbRobotCfg.Controls.AddRange(new Control[] { lblOri, _cbRobotOrientation });
            panel.Controls.Add(gbRobotCfg);
            curY += 75;

            // 地图属性配置
            var gbProps = new GroupBox
            {
                Text = "地图属性设置",
                Location = new Point(10, curY),
                Size = new Size(245, 175)
            };

            var lblName = new Label { Text = "地图名称:", Location = new Point(15, 25), AutoSize = true };
            _tbMapName = new TextBox { Location = new Point(90, 22), Width = 135, Text = "WarehouseMap" };
            _tbMapName.TextChanged += (s, e) => { if (_model.CurrentMap != null) _model.CurrentMap.Name = _tbMapName.Text; };

            var lblW = new Label { Text = "宽度(格):", Location = new Point(15, 55), AutoSize = true };
            _numWidth = new NumericUpDown { Location = new Point(90, 52), Width = 135, Minimum = 5, Maximum = 200, Value = 30 };

            var lblH = new Label { Text = "高度(格):", Location = new Point(15, 85), AutoSize = true };
            _numHeight = new NumericUpDown { Location = new Point(90, 82), Width = 135, Minimum = 5, Maximum = 200, Value = 30 };

            var lblCell = new Label { Text = "单格物理米:", Location = new Point(15, 115), AutoSize = true };
            _numCellSize = new NumericUpDown { Location = new Point(90, 112), Width = 135, Minimum = 0.1M, Maximum = 5.0M, DecimalPlaces = 2, Increment = 0.05M, Value = 0.55M };
            _numCellSize.ValueChanged += (s, e) => { if (_model.CurrentMap != null) _model.CurrentMap.CellSizeMeters = (float)_numCellSize.Value; };

            var btnResize = new Button { Text = "应用尺寸修改", Location = new Point(15, 142), Size = new Size(210, 26) };
            btnResize.Click += (s, e) =>
            {
                int w = (int)_numWidth.Value;
                int h = (int)_numHeight.Value;
                _model.ResizeMap(w, h);
            };

            gbProps.Controls.AddRange(new Control[] { lblName, _tbMapName, lblW, _numWidth, lblH, _numHeight, lblCell, _numCellSize, btnResize });
            panel.Controls.Add(gbProps);
            curY += 185;

            // 操作说明 GroupBox
            var gbHelp = new GroupBox
            {
                Text = "操作指南",
                Location = new Point(10, curY),
                Size = new Size(245, 150)
            };
            var lblTips = new Label
            {
                Location = new Point(10, 20),
                Size = new Size(225, 120),
                Text = "• 鼠标左键：按住拖动可批量绘制选中类型\n• 鼠标右键：按住拖动可直接擦除清空格子\n• 鼠标滚轮：以鼠标为中心缩放视口\n• 鼠标中键 / 空格+拖动：平移视口\n• 快捷键 F：居中自适应窗口\n• Ctrl+Z/Y：撤销 / 重做操作"
            };
            gbHelp.Controls.Add(lblTips);
            panel.Controls.Add(gbHelp);

            return panel;
        }

        private void ActionNewMap()
        {
            // 新建空白地图并在必要时提示未保存变更。
            if (!CheckSavePrompt()) return;
            _model.NewMap("WarehouseMap", 30, 30, 0.55f);
            UpdateUiFromModel();
            _canvas.ResetView();
        }

        private void ActionOpenMap()
        {
            // 弹出打开文件对话框载入地图 JSON 文件。
            if (!CheckSavePrompt()) return;

            string initialDir = MapPathHelper.ResolveMapsDirectory();
            using (var ofd = new OpenFileDialog
            {
                Filter = "仓储地图文件 (*.json)|*.json|所有文件 (*.*)|*.*",
                Title = "导入并编辑已有地图",
                InitialDirectory = initialDir
            })
            {
                if (ofd.ShowDialog(this) == DialogResult.OK)
                {
                    try
                    {
                        var (_, data) = MapLoader.LoadFromFile(ofd.FileName);
                        _model.LoadMap(data, ofd.FileName);
                        UpdateUiFromModel();
                        _canvas.ResetView();
                    }
                    catch (Exception ex)
                    {
                        MessageBox.Show(this, $"地图文件加载失败:\n{ex.Message}", "读取错误", MessageBoxButtons.OK, MessageBoxIcon.Error);
                    }
                }
            }
        }

        private void ActionSaveMap(bool saveAs)
        {
            // 保存当前地图至 JSON 文件并更新已保存状态。
            // saveAs: 是否强制另存为新文件。
            if (!MapLoader.Validate(_model.CurrentMap, out var errors))
            {
                var result = MessageBox.Show(this, $"当前地图存在校验错误，是否仍要强行保存？\n - {string.Join("\n - ", errors)}", "校验未通过警告", MessageBoxButtons.YesNo, MessageBoxIcon.Warning);
                if (result != DialogResult.Yes) return;
            }

            string targetPath = _model.CurrentFilePath;
            if (saveAs || string.IsNullOrWhiteSpace(targetPath))
            {
                string initialDir = MapPathHelper.ResolveMapsDirectory();
                string defaultFileName = $"{(_model.CurrentMap?.Name ?? "map")}.json";
                using (var sfd = new SaveFileDialog
                {
                    Filter = "仓储地图文件 (*.json)|*.json",
                    Title = "保存地图文件",
                    InitialDirectory = initialDir,
                    FileName = defaultFileName
                })
                {
                    if (sfd.ShowDialog(this) != DialogResult.OK) return;
                    targetPath = sfd.FileName;
                }
            }

            try
            {
                MapLoader.SaveToFile(_model.CurrentMap, targetPath);
                _model.MarkSaved(targetPath);
                MessageBox.Show(this, $"地图保存成功:\n{targetPath}", "保存成功", MessageBoxButtons.OK, MessageBoxIcon.Information);
            }
            catch (Exception ex)
            {
                MessageBox.Show(this, $"保存地图文件失败:\n{ex.Message}", "保存失败", MessageBoxButtons.OK, MessageBoxIcon.Error);
            }
        }

        private void ActionOpenMapsFolder()
        {
            // 在文件资源管理器中直接定位并打开 maps 文件夹。
            string mapsDir = MapPathHelper.ResolveMapsDirectory();
            MapPathHelper.OpenMapsFolderInExplorer(mapsDir);
        }

        private void ActionClearContent()
        {
            // 弹出二次确认后清空当前地图元素。
            if (MessageBox.Show(this, "确定清空当前地图上的所有障碍物、站点与机器人吗？", "清空确认", MessageBoxButtons.YesNo, MessageBoxIcon.Question) == DialogResult.Yes)
            {
                _model.ClearContent();
            }
        }

        private void ActionValidateMap()
        {
            // 针对当前地图执行合法性检查并弹出详细诊断结果。
            if (MapLoader.Validate(_model.CurrentMap, out var errors))
            {
                MessageBox.Show(this, "地图合法性校验完全通过！没有发现任何越界、重叠或无效配置。", "校验成功", MessageBoxButtons.OK, MessageBoxIcon.Information);
            }
            else
            {
                MessageBox.Show(this, $"地图校验发现 {errors.Count} 处问题:\n - " + string.Join("\n - ", errors), "校验未通过", MessageBoxButtons.OK, MessageBoxIcon.Warning);
            }
        }

        private bool CheckSavePrompt()
        {
            // 检查当前是否存在未保存修改并在需要时提示用户保存。
            if (!_model.IsDirty) return true;

            var res = MessageBox.Show(this, "当前地图存在未保存的修改，是否立即保存？", "未保存提示", MessageBoxButtons.YesNoCancel, MessageBoxIcon.Question);
            if (res == DialogResult.Cancel) return false;
            if (res == DialogResult.Yes)
            {
                ActionSaveMap(false);
            }
            return true;
        }

        private void OnMapChanged()
        {
            // 地图数据发生变更时刷新统计与状态显示。
            UpdateUiFromModel();
        }

        private void OnHistoryChanged()
        {
            // 历史操作栈变更时更新撤销重做按钮的可用性。
            _menuUndo.Enabled = _model.CanUndo;
            _menuRedo.Enabled = _model.CanRedo;
            _btnUndo.Enabled = _model.CanUndo;
            _btnRedo.Enabled = _model.CanRedo;
            UpdateTitle();
        }

        private void OnCanvasHoverGridChanged(GridPoint? grid)
        {
            // 画布鼠标悬停网格变化时刷新底部坐标显示。
            // grid: 鼠标当前所在的网格点坐标。
            if (grid.HasValue)
            {
                _lblCoords.Text = $"栅格: ({grid.Value.X}, {grid.Value.Y})";
            }
            else
            {
                _lblCoords.Text = "栅格: -";
            }
            _lblZoom.Text = $"缩放: {(int)(_canvas.Zoom * 100)}%";
        }

        private void UpdateUiFromModel()
        {
            // 将模型数据同步到属性编辑输入控件与状态栏。
            if (_model?.CurrentMap == null) return;
            var map = _model.CurrentMap;

            _tbMapName.Text = map.Name;
            _numWidth.Value = map.Width;
            _numHeight.Value = map.Height;
            _numCellSize.Value = (decimal)map.CellSizeMeters;

            int pickCount = map.Stations.Count(s => string.Equals(s.Type, "Pick", StringComparison.OrdinalIgnoreCase));
            int dropCount = map.Stations.Count(s => string.Equals(s.Type, "Drop", StringComparison.OrdinalIgnoreCase));
            int waitCount = map.Stations.Count(s => string.Equals(s.Type, "Waiting", StringComparison.OrdinalIgnoreCase));
            int obsCount = map.Obstacles.Count;
            int robotCount = map.InitialRobots.Count;

            _lblStats.Text = $"尺寸: {map.Width}x{map.Height} | 障碍: {obsCount} | 站点: {map.Stations.Count} (上:{pickCount} 卸:{dropCount} 待:{waitCount}) | 机器人: {robotCount}";
            _lblFilePath.Text = string.IsNullOrWhiteSpace(_model.CurrentFilePath) ? "新地图(未保存)" : Path.GetFileName(_model.CurrentFilePath);
            UpdateTitle();
        }

        private void UpdateTitle()
        {
            // 根据当前关联文件路径与脏状态更新窗体标题栏。
            string dirtyMark = _model.IsDirty ? " *" : "";
            string fileInfo = string.IsNullOrWhiteSpace(_model.CurrentFilePath) ? "未命名地图" : Path.GetFileName(_model.CurrentFilePath);
            Text = $"仓储网格地图编辑器 - [{fileInfo}{dirtyMark}]";
        }

        protected override void OnFormClosing(FormClosingEventArgs e)
        {
            // 窗体关闭前核查未保存修改并允许取消退出。
            // e: 窗体关闭事件参数。
            base.OnFormClosing(e);
            if (!CheckSavePrompt())
            {
                e.Cancel = true;
            }
        }

        protected override void OnKeyDown(KeyEventArgs e)
        {
            // 处理窗体全局快捷键响应，支持键盘快速缩放与笔刷切换。
            // e: 按键事件参数。
            base.OnKeyDown(e);
            if (e.KeyCode == Keys.F && !e.Control && !e.Alt)
            {
                _canvas.ResetView();
                e.Handled = true;
            }
            else if (e.KeyCode == Keys.D1 || e.KeyCode == Keys.NumPad1)
            {
                _rbObstacle.Checked = true;
                e.Handled = true;
            }
            else if (e.KeyCode == Keys.D2 || e.KeyCode == Keys.NumPad2)
            {
                _rbPick.Checked = true;
                e.Handled = true;
            }
            else if (e.KeyCode == Keys.D3 || e.KeyCode == Keys.NumPad3)
            {
                _rbDrop.Checked = true;
                e.Handled = true;
            }
            else if (e.KeyCode == Keys.D4 || e.KeyCode == Keys.NumPad4)
            {
                _rbWaiting.Checked = true;
                e.Handled = true;
            }
            else if (e.KeyCode == Keys.D5 || e.KeyCode == Keys.NumPad5)
            {
                _rbRobot.Checked = true;
                e.Handled = true;
            }
            else if (e.KeyCode == Keys.D6 || e.KeyCode == Keys.NumPad6)
            {
                _rbEraser.Checked = true;
                e.Handled = true;
            }
        }
    }
}
