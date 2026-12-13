using System;
using System.Drawing;
using System.Linq;
using System.Windows.Forms;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Tasks;
using WarehouseGridSimulation.Skia.Controls;
using WarehouseGridSimulation.Skia.Rendering;
using WarehouseGridSimulation.Skia.UI;

namespace WarehouseGridSimulation.Skia.Forms
{
    /// <summary>
    /// 承载手写 WinForms 控制面板创建、布局和事件绑定的窗体分部类。
    /// </summary>
    public sealed partial class MainForm
    {
        private const int ControlPanelNormalWidth = 340;
        private const int ControlPanelMinimizedWidth = 36;
        private bool _isGuiPanelMinimized = false;

        private Panel _controlPanel;
        private Panel _pnlMinimizedGuiBar;
        private Button _btnMinimizeGuiPanel;
        private Button _btnExpandGuiPanel;
        private Button _btnLoadMap;
        private ComboBox _cmbMode;

        // 单机控制面板控件字段
        private Panel _pnlSingleMode;
        private ComboBox _cmbAlgorithm;
        private Label _lblTargetInfo;
        private Button _btnStartNavigation;
        private Button _btnCancelNavigation;
        private Button _btnMoveForward;
        private Button _btnTurnLeft;
        private Button _btnTurnRight;
        private Button _btnResetPosition;

        // 多机控制面板控件字段
        private Panel _pnlMultiMode;
        private ComboBox _cmbRobotCount;
        private Button _btnRandomizeRobots;
        private CheckBox _chkShowTargetLines;
        private CheckBox _chkEndlessMode;
        private ComboBox _cmbMultiAlgorithm;
        private Panel _pnlWhcaParams;
        private NumericUpDown _numWhcaK;
        private Panel _pnlEcbsParams;
        private NumericUpDown _numEcbsW;
        private Button _btnStartMultiNav;
        private Button _btnStopMultiNav;
        private Button _btnConfirmManualControl;
        private Button _btnExitManualControl;
        private Label _lblMultiInfo;

        // 通用参数控制面板控件字段
        private Panel _pnlCommonParams;
        private CheckBox _chkShowPath;
        private ComboBox _cmbSimulationSpeed;
        private Label _lblSimulationSpeedStatus;
        private NumericUpDown _numSpeed;
        private TrackBar _trackSpeed;
        private NumericUpDown _numAccel;
        private TrackBar _trackAccel;
        private NumericUpDown _numTurnSpeed;
        private NumericUpDown _numTurnAccel;
        private Button _btnResetParams;

        // 分拣模式专属控件字段
        private Panel _pnlSortingMode;
        private TabControl _tabSortingUpper;
        private TabPage _tabSortingDispatch;
        private TabPage _tabSortingDynamics;

        // 分拣模式 - 调度配置选项卡控件
        private ComboBox _cmbSortingRobotCount;
        private ComboBox _cmbSortingAlgorithm;
        private Panel _pnlSortingWhcaParams;
        private NumericUpDown _numSortingWhcaK;
        private Panel _pnlSortingEcbsParams;
        private NumericUpDown _numSortingEcbsW;
        private NumericUpDown _numSortingLoadingTime;
        private NumericUpDown _numSortingUnloadingTime;
        private Button _btnSortingRandomize;
        private CheckBox _chkSortingShowTargetLines;
        private CheckBox _chkSortingEndlessMode;
        private Button _btnSortingConfirmManual;
        private Button _btnSortingExitManual;
        private Label _lblSortingInfo;
        private ComboBox _cmbSortingSimulationSpeed;
        private Label _lblSortingSimulationSpeedStatus;
        private CheckBox _chkSimulationTimeDispatch;
        private NumericUpDown _numSimulationTimeDispatchInterval;

        // 分拣模式 - 运动参数分页子选项卡控件
        private TabControl _tabDynamicsSub;
        private TabPage _pageLinearDynamics;
        private TabPage _pageAngularDynamics;
        private CheckBox _chkSortingShowPath;
        private NumericUpDown _numSortingSpeed;
        private TrackBar _trackSortingSpeed;
        private NumericUpDown _numSortingAccel;
        private TrackBar _trackSortingAccel;
        private Button _btnSortingResetLinear;
        private NumericUpDown _numSortingTurnSpeed;
        private TrackBar _trackSortingTurnSpeed;
        private NumericUpDown _numSortingTurnAccel;
        private TrackBar _trackSortingTurnAccel;
        private Button _btnSortingResetAngular;

        // 分拣模式 - 下半部分机器人管理与任务池看板控件
        private Panel _pnlSortingBottom;
        private TabControl _tabSortingBottom;
        private TabPage _tabSortingRobots;
        private TabPage _tabSortingTasks;
        private Button _btnAddRobot;
        private Button _btnDeleteRobot;
        private Button _btnStartSorting;
        private Button _btnStopSorting;
        private DataGridView _gridRobotStatus;
        private DataGridView _gridSortingTasks;
        private Button _btnGenerateTask;
        private Button _btnClearCompletedTasks;
        private bool _isUpdatingGridSelection;

        private void InitializeControls()
        {
            // 初始化控件布局并挂载右侧控制面板与绘图画布。
            SuspendLayout();

            _controlPanel = new Panel();
            _controlPanel.SuspendLayout();
            _controlPanel.Dock = DockStyle.Right;
            _controlPanel.Width = ControlPanelNormalWidth;
            _controlPanel.BackColor = Color.White;
            _controlPanel.BorderStyle = BorderStyle.FixedSingle;
            _controlPanel.AutoScroll = true;

            BuildControlPanelContent();

            _controlPanel.ResumeLayout(false);
            _controlPanel.PerformLayout();

            _skiaCanvas = new SkiaCanvasControl();
            _skiaCanvas.Dock = DockStyle.Fill;
            _skiaCanvas.TabStop = true;
            _skiaCanvas.PreviewKeyDown += (s, e) =>
            {
                switch (e.KeyCode)
                {
                    case Keys.Up:
                    case Keys.Down:
                    case Keys.Left:
                    case Keys.Right:
                    case Keys.Space:
                        e.IsInputKey = true;
                        break;
                }
            };
            _skiaCanvas.PaintSurface += OnPaintSkiaSurface;
            _skiaCanvas.MouseDown += OnCanvasMouseDown;
            _skiaCanvas.MouseMove += OnCanvasMouseMove;
            _skiaCanvas.MouseUp += OnCanvasMouseUp;
            _skiaCanvas.MouseWheel += OnCanvasMouseWheel;

            Controls.Add(_skiaCanvas);
            Controls.Add(_controlPanel);

            ResumeLayout(false);
            PerformLayout();
        }

        private void BuildControlPanelContent()
        {
            // 构建右侧控制面板内部的折叠条与模式选择控件。
            _pnlMinimizedGuiBar = new Panel();
            _pnlMinimizedGuiBar.Dock = DockStyle.Fill;
            _pnlMinimizedGuiBar.BackColor = Color.FromArgb(246, 248, 251);
            _pnlMinimizedGuiBar.Visible = false;
            _pnlMinimizedGuiBar.Cursor = Cursors.Hand;
            _pnlMinimizedGuiBar.Click += delegate { SetGuiPanelMinimized(false); };
            _pnlMinimizedGuiBar.Paint += OnMinimizedGuiBarPaint;

            _btnExpandGuiPanel = new Button();
            _btnExpandGuiPanel.Text = "◀";
            _btnExpandGuiPanel.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            _btnExpandGuiPanel.Location = new Point(6, 8);
            _btnExpandGuiPanel.Size = new Size(24, 24);
            _btnExpandGuiPanel.FlatStyle = FlatStyle.Flat;
            _btnExpandGuiPanel.FlatAppearance.BorderSize = 1;
            _btnExpandGuiPanel.FlatAppearance.BorderColor = Color.FromArgb(180, 195, 210);
            _btnExpandGuiPanel.BackColor = Color.FromArgb(235, 242, 250);
            _btnExpandGuiPanel.ForeColor = Color.FromArgb(40, 60, 85);
            _btnExpandGuiPanel.Cursor = Cursors.Hand;
            _btnExpandGuiPanel.Click += delegate { SetGuiPanelMinimized(false); };

            ToolTip toolTip = new ToolTip();
            toolTip.SetToolTip(_btnExpandGuiPanel, "展开参数调节与控制面板");
            toolTip.SetToolTip(_pnlMinimizedGuiBar, "点击展开参数调节与控制面板");

            _pnlMinimizedGuiBar.Controls.Add(_btnExpandGuiPanel);
            _controlPanel.Controls.Add(_pnlMinimizedGuiBar);

            int currentY = 16;

            Label lblTitle = new Label();
            lblTitle.Text = "参数调节与寻路控制";
            lblTitle.Font = new Font("Microsoft YaHei", 10.5f, FontStyle.Bold);
            lblTitle.ForeColor = Color.FromArgb(30, 45, 60);
            lblTitle.Location = new Point(8, currentY);
            lblTitle.Size = new Size(270, 24);
            _controlPanel.Controls.Add(lblTitle);

            _btnMinimizeGuiPanel = new Button();
            _btnMinimizeGuiPanel.Text = "▶";
            _btnMinimizeGuiPanel.Font = new Font("Microsoft YaHei", 8f, FontStyle.Bold);
            _btnMinimizeGuiPanel.Location = new Point(298, currentY - 2);
            _btnMinimizeGuiPanel.Size = new Size(26, 24);
            _btnMinimizeGuiPanel.FlatStyle = FlatStyle.Flat;
            _btnMinimizeGuiPanel.FlatAppearance.BorderSize = 1;
            _btnMinimizeGuiPanel.FlatAppearance.BorderColor = Color.FromArgb(195, 205, 215);
            _btnMinimizeGuiPanel.BackColor = Color.FromArgb(242, 246, 250);
            _btnMinimizeGuiPanel.ForeColor = Color.FromArgb(50, 70, 95);
            _btnMinimizeGuiPanel.Cursor = Cursors.Hand;
            _btnMinimizeGuiPanel.Click += delegate { SetGuiPanelMinimized(true); };
            toolTip.SetToolTip(_btnMinimizeGuiPanel, "最小化收起控制面板 (最大化视口)");
            _controlPanel.Controls.Add(_btnMinimizeGuiPanel);
            currentY += 34;

            _controlPanel.Controls.Add(CreateHorizontalSeparator(currentY, 304));
            currentY += 14;

            Label lblModeTitle = new Label();
            lblModeTitle.Text = "运行模式选择:";
            lblModeTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblModeTitle.Location = new Point(8, currentY);
            lblModeTitle.Size = new Size(304, 20);
            _controlPanel.Controls.Add(lblModeTitle);
            currentY += 22;

            _cmbMode = new ComboBox();
            _cmbMode.DropDownStyle = ComboBoxStyle.DropDownList;
            _cmbMode.Font = new Font("Microsoft YaHei", 8.5f);
            _cmbMode.Location = new Point(8, currentY);
            _cmbMode.Size = new Size(304, 24);
            _cmbMode.Items.Add("单机移动模式 (手动指定目标)");
            _cmbMode.Items.Add("多机调度模式 (自动协同调度)");
            _cmbMode.Items.Add("分拣模式 (机群协同作业)");
            _cmbMode.SelectedIndex = 0;
            _cmbMode.SelectedIndexChanged += OnModeSelectedIndexChanged;
            _controlPanel.Controls.Add(_cmbMode);
            currentY += 32;

            _btnLoadMap = new Button();
            _btnLoadMap.Text = "加载地图 JSON";
            _btnLoadMap.Location = new Point(8, currentY);
            _btnLoadMap.Size = new Size(304, 28);
            _btnLoadMap.BackColor = Color.FromArgb(235, 245, 255);
            _btnLoadMap.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            _btnLoadMap.ForeColor = Color.FromArgb(0, 100, 200);
            _btnLoadMap.Cursor = Cursors.Hand;
            _btnLoadMap.Click += delegate { HandleLoadMap(); };
            _controlPanel.Controls.Add(_btnLoadMap);
            currentY += 36;

            _controlPanel.Controls.Add(CreateHorizontalSeparator(currentY, 304));
            currentY += 14;

            int modePanelTop = currentY;

            // 1. 单机模式专用控制面板
            _pnlSingleMode = new Panel();
            _pnlSingleMode.SuspendLayout();
            _pnlSingleMode.Location = new Point(8, modePanelTop);
            _pnlSingleMode.Width = 322;

            int sY = 0;

            // 1.1 寻路算法选择
            Label lblAlgoTitle = new Label();
            lblAlgoTitle.Text = "寻路规划算法 (单机):";
            lblAlgoTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblAlgoTitle.Location = new Point(8, sY);
            lblAlgoTitle.Size = new Size(304, 20);
            _pnlSingleMode.Controls.Add(lblAlgoTitle);
            sY += 22;

            _cmbAlgorithm = new ComboBox();
            _cmbAlgorithm.DropDownStyle = ComboBoxStyle.DropDownList;
            _cmbAlgorithm.Font = new Font("Microsoft YaHei", 8.5f);
            _cmbAlgorithm.Location = new Point(8, sY);
            _cmbAlgorithm.Size = new Size(304, 24);
            _cmbAlgorithm.Items.Add("A* 算法 (曼哈顿距离启发式)");
            _cmbAlgorithm.Items.Add("Dijkstra 算法 (无启发式)");
            _cmbAlgorithm.SelectedIndex = 0;
            _cmbAlgorithm.SelectedIndexChanged += OnAlgorithmSelectedIndexChanged;
            _pnlSingleMode.Controls.Add(_cmbAlgorithm);
            sY += 30;

            _pnlSingleMode.Controls.Add(CreateHorizontalSeparator(sY, 304));
            sY += 12;

            // 1.2 目标设置与导航操作
            Label lblTargetGroupTitle = new Label();
            lblTargetGroupTitle.Text = "目标网格 (点击地图设置):";
            lblTargetGroupTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblTargetGroupTitle.Location = new Point(8, sY);
            lblTargetGroupTitle.Size = new Size(304, 20);
            _pnlSingleMode.Controls.Add(lblTargetGroupTitle);
            sY += 22;

            _lblTargetInfo = new Label();
            _lblTargetInfo.Text = "未设置目标 (在地图中单击网格)";
            _lblTargetInfo.Font = new Font("Microsoft YaHei", 8.5f);
            _lblTargetInfo.ForeColor = Color.FromArgb(120, 130, 140);
            _lblTargetInfo.Location = new Point(8, sY);
            _lblTargetInfo.Size = new Size(304, 22);
            _pnlSingleMode.Controls.Add(_lblTargetInfo);
            sY += 26;

            _btnStartNavigation = new Button();
            _btnStartNavigation.Text = "确定目标并自动移动";
            _btnStartNavigation.Location = new Point(8, sY);
            _btnStartNavigation.Size = new Size(304, 28);
            _btnStartNavigation.BackColor = Color.FromArgb(230, 245, 255);
            _btnStartNavigation.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            _btnStartNavigation.ForeColor = Color.FromArgb(0, 100, 200);
            _btnStartNavigation.Cursor = Cursors.Hand;
            _btnStartNavigation.Click += delegate { HandleStartNavigation(); };
            _pnlSingleMode.Controls.Add(_btnStartNavigation);
            sY += 32;

            _btnCancelNavigation = new Button();
            _btnCancelNavigation.Text = "取消导航";
            _btnCancelNavigation.Location = new Point(8, sY);
            _btnCancelNavigation.Size = new Size(304, 28);
            _btnCancelNavigation.Font = new Font("Microsoft YaHei", 8.5f);
            _btnCancelNavigation.Cursor = Cursors.Hand;
            _btnCancelNavigation.Click += delegate { HandleCancelNavigation(); };
            _pnlSingleMode.Controls.Add(_btnCancelNavigation);
            sY += 32;

            _pnlSingleMode.Controls.Add(CreateHorizontalSeparator(sY, 304));
            sY += 12;

            // 1.3 手动动作控制
            Label lblActions = new Label();
            lblActions.Text = "手动控制 (或使用键盘):";
            lblActions.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblActions.Location = new Point(8, sY);
            lblActions.Size = new Size(304, 20);
            _pnlSingleMode.Controls.Add(lblActions);
            sY += 24;

            _btnMoveForward = new Button();
            _btnMoveForward.Text = "前进 [长按 W / ↑]";
            _btnMoveForward.Location = new Point(8, sY);
            _btnMoveForward.Size = new Size(304, 28);
            _btnMoveForward.BackColor = Color.FromArgb(235, 245, 255);
            _btnMoveForward.Font = new Font("Microsoft YaHei", 8.5f);
            _btnMoveForward.Cursor = Cursors.Hand;
            _btnMoveForward.MouseDown += (s, e) => { if (e.Button == MouseButtons.Left) SetManualForward(true); };
            _btnMoveForward.MouseUp += (s, e) => { if (e.Button == MouseButtons.Left) SetManualForward(false); };
            _btnMoveForward.MouseLeave += (s, e) => { SetManualForward(false); };
            _pnlSingleMode.Controls.Add(_btnMoveForward);
            sY += 32;

            _btnTurnLeft = new Button();
            _btnTurnLeft.Text = "左转 [长按 A / ←]";
            _btnTurnLeft.Location = new Point(8, sY);
            _btnTurnLeft.Size = new Size(148, 28);
            _btnTurnLeft.Font = new Font("Microsoft YaHei", 8.5f);
            _btnTurnLeft.Cursor = Cursors.Hand;
            _btnTurnLeft.MouseDown += (s, e) => { if (e.Button == MouseButtons.Left) SetManualTurnLeft(true); };
            _btnTurnLeft.MouseUp += (s, e) => { if (e.Button == MouseButtons.Left) SetManualTurnLeft(false); };
            _btnTurnLeft.MouseLeave += (s, e) => { SetManualTurnLeft(false); };
            _pnlSingleMode.Controls.Add(_btnTurnLeft);

            _btnTurnRight = new Button();
            _btnTurnRight.Text = "右转 [长按 D / →]";
            _btnTurnRight.Location = new Point(164, sY);
            _btnTurnRight.Size = new Size(148, 28);
            _btnTurnRight.Font = new Font("Microsoft YaHei", 8.5f);
            _btnTurnRight.Cursor = Cursors.Hand;
            _btnTurnRight.MouseDown += (s, e) => { if (e.Button == MouseButtons.Left) SetManualTurnRight(true); };
            _btnTurnRight.MouseUp += (s, e) => { if (e.Button == MouseButtons.Left) SetManualTurnRight(false); };
            _btnTurnRight.MouseLeave += (s, e) => { SetManualTurnRight(false); };
            _pnlSingleMode.Controls.Add(_btnTurnRight);
            sY += 32;

            _btnResetPosition = new Button();
            _btnResetPosition.Text = "复位到中心 [空格]";
            _btnResetPosition.Location = new Point(8, sY);
            _btnResetPosition.Size = new Size(304, 28);
            _btnResetPosition.Font = new Font("Microsoft YaHei", 8.5f);
            _btnResetPosition.Cursor = Cursors.Hand;
            _btnResetPosition.Click += delegate { HandleResetPosition(); };
            _pnlSingleMode.Controls.Add(_btnResetPosition);
            sY += 32;

            _pnlSingleMode.Height = sY;
            _pnlSingleMode.ResumeLayout(false);
            _controlPanel.Controls.Add(_pnlSingleMode);

            // 2. 多机模式专用控制面板
            _pnlMultiMode = new Panel();
            _pnlMultiMode.SuspendLayout();
            _pnlMultiMode.Location = new Point(8, modePanelTop);
            _pnlMultiMode.Width = 322;
            _pnlMultiMode.Visible = false;

            int mY = 0;
            Label lblMultiTitle = new Label();
            lblMultiTitle.Text = "多机调度配置:";
            lblMultiTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblMultiTitle.Location = new Point(8, mY);
            lblMultiTitle.Size = new Size(304, 20);
            _pnlMultiMode.Controls.Add(lblMultiTitle);
            mY += 22;

            Label lblCountTitle = new Label();
            lblCountTitle.Text = "机器人与目标点数量:";
            lblCountTitle.Font = new Font("Microsoft YaHei", 8.5f);
            lblCountTitle.ForeColor = Color.FromArgb(70, 80, 95);
            lblCountTitle.Location = new Point(8, mY);
            lblCountTitle.Size = new Size(304, 20);
            _pnlMultiMode.Controls.Add(lblCountTitle);
            mY += 22;

            _cmbRobotCount = new ComboBox();
            _cmbRobotCount.DropDownStyle = ComboBoxStyle.DropDownList;
            _cmbRobotCount.Font = new Font("Microsoft YaHei", 8.5f);
            _cmbRobotCount.Location = new Point(8, mY);
            _cmbRobotCount.Size = new Size(304, 24);
            _cmbRobotCount.Items.AddRange(new object[] { 5, 10, 20, 50, 100, 200 });
            _cmbRobotCount.SelectedItem = 20;
            _cmbRobotCount.SelectedIndexChanged += OnRobotCountSelectedIndexChanged;
            _pnlMultiMode.Controls.Add(_cmbRobotCount);
            mY += 30;

            _btnRandomizeRobots = new Button();
            _btnRandomizeRobots.Text = "随机生成机群与对角目标点";
            _btnRandomizeRobots.Location = new Point(8, mY);
            _btnRandomizeRobots.Size = new Size(304, 28);
            _btnRandomizeRobots.BackColor = Color.FromArgb(245, 235, 255);
            _btnRandomizeRobots.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            _btnRandomizeRobots.ForeColor = Color.FromArgb(120, 50, 180);
            _btnRandomizeRobots.Cursor = Cursors.Hand;
            _btnRandomizeRobots.Click += delegate { HandleRandomizeRobots(); };
            _pnlMultiMode.Controls.Add(_btnRandomizeRobots);
            mY += 32;

            _chkShowTargetLines = new CheckBox();
            _chkShowTargetLines.Text = "开启目标连线";
            _chkShowTargetLines.Font = new Font("Microsoft YaHei", 8.5f);
            _chkShowTargetLines.Checked = false;
            _chkShowTargetLines.Location = new Point(8, mY);
            _chkShowTargetLines.Size = new Size(146, 22);
            _chkShowTargetLines.CheckedChanged += delegate
            {
                _chkShowTargetLinesChecked = _chkShowTargetLines.Checked;
                _skiaCanvas?.Invalidate();
            };
            _pnlMultiMode.Controls.Add(_chkShowTargetLines);

            _chkEndlessMode = new CheckBox();
            _chkEndlessMode.Text = "开启无尽巡航";
            _chkEndlessMode.Font = new Font("Microsoft YaHei", 8.5f);
            _chkEndlessMode.Checked = true;
            _chkEndlessMode.ForeColor = Color.FromArgb(180, 80, 0);
            _chkEndlessMode.Location = new Point(160, mY);
            _chkEndlessMode.Size = new Size(152, 22);
            _chkEndlessMode.CheckedChanged += delegate
            {
                _uiController.SetEndlessMode(_chkEndlessMode.Checked);
            };
            _pnlMultiMode.Controls.Add(_chkEndlessMode);
            mY += 26;

            _pnlMultiMode.Controls.Add(CreateHorizontalSeparator(mY, 304));
            mY += 12;

            Label lblMultiAlgoTitle = new Label();
            lblMultiAlgoTitle.Text = "多机协同调度算法:";
            lblMultiAlgoTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblMultiAlgoTitle.Location = new Point(8, mY);
            lblMultiAlgoTitle.Size = new Size(304, 20);
            _pnlMultiMode.Controls.Add(lblMultiAlgoTitle);
            mY += 22;

            _cmbMultiAlgorithm = new ComboBox();
            _cmbMultiAlgorithm.DropDownStyle = ComboBoxStyle.DropDownList;
            _cmbMultiAlgorithm.Font = new Font("Microsoft YaHei", 8.5f);
            _cmbMultiAlgorithm.Location = new Point(8, mY);
            _cmbMultiAlgorithm.Size = new Size(304, 24);
            _cmbMultiAlgorithm.SelectedIndexChanged += OnMultiAlgorithmSelectedIndexChanged;
            _pnlMultiMode.Controls.Add(_cmbMultiAlgorithm);
            mY += 30;

            _pnlWhcaParams = new Panel();
            _pnlWhcaParams.Location = new Point(8, mY);
            _pnlWhcaParams.Size = new Size(304, 26);
            _pnlWhcaParams.Visible = false;

            Label lblWhcaK = new Label();
            lblWhcaK.Text = "时间窗口 K (步长):";
            lblWhcaK.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblWhcaK.Location = new Point(0, 3);
            lblWhcaK.Size = new Size(110, 20);
            _pnlWhcaParams.Controls.Add(lblWhcaK);

            _numWhcaK = new NumericUpDown();
            _numWhcaK.Location = new Point(120, 1);
            _numWhcaK.Size = new Size(175, 22);
            _numWhcaK.Minimum = 4;
            _numWhcaK.Maximum = 64;
            _numWhcaK.Value = 18;
            _numWhcaK.Increment = 2;
            _pnlWhcaParams.Controls.Add(_numWhcaK);
            _pnlMultiMode.Controls.Add(_pnlWhcaParams);

            _pnlEcbsParams = new Panel();
            _pnlEcbsParams.Location = new Point(8, mY);
            _pnlEcbsParams.Size = new Size(304, 26);
            _pnlEcbsParams.Visible = true;

            Label lblEcbsW = new Label();
            lblEcbsW.Text = "次优解因子 w:";
            lblEcbsW.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblEcbsW.Location = new Point(0, 3);
            lblEcbsW.Size = new Size(110, 20);
            _pnlEcbsParams.Controls.Add(lblEcbsW);

            _numEcbsW = new NumericUpDown();
            _numEcbsW.Location = new Point(120, 1);
            _numEcbsW.Size = new Size(175, 22);
            _numEcbsW.DecimalPlaces = 2;
            _numEcbsW.Minimum = 1.05m;
            _numEcbsW.Maximum = 2.50m;
            _numEcbsW.Value = 1.30m;
            _numEcbsW.Increment = 0.05m;
            _pnlEcbsParams.Controls.Add(_numEcbsW);
            _pnlMultiMode.Controls.Add(_pnlEcbsParams);
            mY += 30;

            _btnStartMultiNav = new Button();
            _btnStartMultiNav.Text = "执行多机协同调度导航";
            _btnStartMultiNav.Location = new Point(8, mY);
            _btnStartMultiNav.Size = new Size(304, 28);
            _btnStartMultiNav.BackColor = Color.FromArgb(230, 245, 255);
            _btnStartMultiNav.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            _btnStartMultiNav.ForeColor = Color.FromArgb(0, 100, 200);
            _btnStartMultiNav.Cursor = Cursors.Hand;
            _btnStartMultiNav.Click += delegate { HandleStartMultiNavigation(); };
            _pnlMultiMode.Controls.Add(_btnStartMultiNav);
            mY += 32;

            _btnStopMultiNav = new Button();
            _btnStopMultiNav.Text = "停止多机调度";
            _btnStopMultiNav.Location = new Point(8, mY);
            _btnStopMultiNav.Size = new Size(304, 28);
            _btnStopMultiNav.Font = new Font("Microsoft YaHei", 8.5f);
            _btnStopMultiNav.Cursor = Cursors.Hand;
            _btnStopMultiNav.Click += delegate { HandleStopMultiNavigation(); };
            _pnlMultiMode.Controls.Add(_btnStopMultiNav);
            mY += 32;

            _btnConfirmManualControl = new Button();
            _btnConfirmManualControl.Text = "确认手动控制选中小车";
            _btnConfirmManualControl.Location = new Point(8, mY);
            _btnConfirmManualControl.Size = new Size(148, 26);
            _btnConfirmManualControl.Font = new Font("Microsoft YaHei", 8f, FontStyle.Bold);
            _btnConfirmManualControl.BackColor = Color.FromArgb(255, 245, 220);
            _btnConfirmManualControl.ForeColor = Color.FromArgb(180, 80, 0);
            _btnConfirmManualControl.Cursor = Cursors.Hand;
            _btnConfirmManualControl.Click += delegate { HandleConfirmManualControl(); };
            _pnlMultiMode.Controls.Add(_btnConfirmManualControl);

            _btnExitManualControl = new Button();
            _btnExitManualControl.Text = "退出手动控制";
            _btnExitManualControl.Location = new Point(164, mY);
            _btnExitManualControl.Size = new Size(148, 26);
            _btnExitManualControl.Font = new Font("Microsoft YaHei", 8f);
            _btnExitManualControl.Cursor = Cursors.Hand;
            _btnExitManualControl.Click += delegate { HandleExitManualControl(); };
            _pnlMultiMode.Controls.Add(_btnExitManualControl);
            mY += 30;

            _lblMultiInfo = new Label();
            _lblMultiInfo.Text = "机群: 20台 | 目标: 20个 (就绪待命)";
            _lblMultiInfo.Font = new Font("Microsoft YaHei", 8.5f);
            _lblMultiInfo.ForeColor = Color.FromArgb(40, 140, 60);
            _lblMultiInfo.Location = new Point(8, mY);
            _lblMultiInfo.Size = new Size(304, 32);
            _pnlMultiMode.Controls.Add(_lblMultiInfo);
            mY += 36;

            _pnlMultiMode.Height = mY;
            _btnConfirmManualControl.Enabled = false;
            _btnExitManualControl.Enabled = false;
            _pnlMultiMode.ResumeLayout(false);
            _controlPanel.Controls.Add(_pnlMultiMode);

            // 3. 通用参数设置面板 (速度、加速度、角速度与显示设置)
            _pnlCommonParams = new Panel();
            _pnlCommonParams.SuspendLayout();
            _pnlCommonParams.Location = new Point(8, modePanelTop + _pnlSingleMode.Height + 8);
            _pnlCommonParams.Width = 322;

            int cY = 0;
            _pnlCommonParams.Controls.Add(CreateHorizontalSeparator(cY, 304));
            cY += 12;

            _chkShowPath = new CheckBox();
            _chkShowPath.Text = "开启路径可视化轨迹";
            _chkShowPath.Font = new Font("Microsoft YaHei", 8.5f);
            _chkShowPath.Checked = true;
            _chkShowPath.Location = new Point(8, cY);
            _chkShowPath.Size = new Size(304, 22);
            _chkShowPath.CheckedChanged += delegate
            {
                _chkShowPathChecked = _chkShowPath.Checked;
                _skiaCanvas?.Invalidate();
            };
            _pnlCommonParams.Controls.Add(_chkShowPath);
            cY += 28;

            var lblSimulationSpeed = new Label();
            lblSimulationSpeed.Text = "仿真倍率:";
            lblSimulationSpeed.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblSimulationSpeed.Location = new Point(8, cY);
            lblSimulationSpeed.Size = new Size(125, 22);
            _pnlCommonParams.Controls.Add(lblSimulationSpeed);

            _cmbSimulationSpeed = new ComboBox();
            _cmbSimulationSpeed.DropDownStyle = ComboBoxStyle.DropDownList;
            _cmbSimulationSpeed.Items.AddRange(new object[] { "1×", "2×", "5×" });
            _cmbSimulationSpeed.SelectedIndex = 0;
            _cmbSimulationSpeed.Location = new Point(140, cY - 2);
            _cmbSimulationSpeed.Size = new Size(155, 24);
            _cmbSimulationSpeed.SelectedIndexChanged += OnSimulationSpeedSelectedIndexChanged;
            _pnlCommonParams.Controls.Add(_cmbSimulationSpeed);

            _lblSimulationSpeedStatus = new Label();
            _lblSimulationSpeedStatus.Text = "实际倍率: 1×";
            _lblSimulationSpeedStatus.Font = new Font("Microsoft YaHei", 8f);
            _lblSimulationSpeedStatus.ForeColor = Color.FromArgb(70, 100, 130);
            _lblSimulationSpeedStatus.Location = new Point(140, cY + 20);
            _lblSimulationSpeedStatus.Size = new Size(155, 18);
            _pnlCommonParams.Controls.Add(_lblSimulationSpeedStatus);
            cY += 42;

            _pnlCommonParams.Controls.Add(CreateHorizontalSeparator(cY, 304));
            cY += 12;

            // 最大速度调节
            Label lblSpeedTitle = new Label();
            lblSpeedTitle.Text = "最大速度 (m/s):";
            lblSpeedTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblSpeedTitle.Location = new Point(8, cY);
            lblSpeedTitle.Size = new Size(125, 20);
            _pnlCommonParams.Controls.Add(lblSpeedTitle);

            _numSpeed = new NumericUpDown();
            _numSpeed.Location = new Point(140, cY - 2);
            _numSpeed.Size = new Size(155, 22);
            _numSpeed.DecimalPlaces = 2;
            _numSpeed.Increment = 0.1m;
            _numSpeed.Minimum = 0.20m;
            _numSpeed.Maximum = 4.00m;
            _numSpeed.Value = 1.50m;
            _numSpeed.ValueChanged += OnNumSpeedValueChanged;
            _pnlCommonParams.Controls.Add(_numSpeed);
            cY += 26;

            _trackSpeed = new TrackBar();
            _trackSpeed.Location = new Point(4, cY);
            _trackSpeed.Size = new Size(295, 45);
            _trackSpeed.Minimum = 20;
            _trackSpeed.Maximum = 400;
            _trackSpeed.TickFrequency = 40;
            _trackSpeed.Value = 150;
            _trackSpeed.Scroll += OnTrackSpeedScroll;
            _pnlCommonParams.Controls.Add(_trackSpeed);
            cY += 50;

            // 加速度调节
            Label lblAccelTitle = new Label();
            lblAccelTitle.Text = "加速度 (m/s²):";
            lblAccelTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblAccelTitle.Location = new Point(8, cY);
            lblAccelTitle.Size = new Size(125, 20);
            _pnlCommonParams.Controls.Add(lblAccelTitle);

            _numAccel = new NumericUpDown();
            _numAccel.Location = new Point(140, cY - 2);
            _numAccel.Size = new Size(155, 22);
            _numAccel.DecimalPlaces = 2;
            _numAccel.Increment = 0.2m;
            _numAccel.Minimum = 0.20m;
            _numAccel.Maximum = 6.00m;
            _numAccel.Value = 1.50m;
            _numAccel.ValueChanged += OnNumAccelValueChanged;
            _pnlCommonParams.Controls.Add(_numAccel);
            cY += 26;

            _trackAccel = new TrackBar();
            _trackAccel.Location = new Point(4, cY);
            _trackAccel.Size = new Size(295, 45);
            _trackAccel.Minimum = 20;
            _trackAccel.Maximum = 600;
            _trackAccel.TickFrequency = 60;
            _trackAccel.Value = 150;
            _trackAccel.Scroll += OnTrackAccelScroll;
            _pnlCommonParams.Controls.Add(_trackAccel);
            cY += 50;

            // 角速度与角加速度调节
            Label lblTurnSpeedTitle = new Label();
            lblTurnSpeedTitle.Text = "角速度 (°/s):";
            lblTurnSpeedTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblTurnSpeedTitle.Location = new Point(8, cY);
            lblTurnSpeedTitle.Size = new Size(125, 20);
            _pnlCommonParams.Controls.Add(lblTurnSpeedTitle);

            _numTurnSpeed = new NumericUpDown();
            _numTurnSpeed.Location = new Point(140, cY - 2);
            _numTurnSpeed.Size = new Size(155, 22);
            _numTurnSpeed.Minimum = 30;
            _numTurnSpeed.Maximum = 360;
            _numTurnSpeed.Increment = 15;
            _numTurnSpeed.Value = 180;
            _numTurnSpeed.ValueChanged += OnNumTurnSpeedValueChanged;
            _pnlCommonParams.Controls.Add(_numTurnSpeed);
            cY += 26;

            Label lblTurnAccelTitle = new Label();
            lblTurnAccelTitle.Text = "角加速度 (°/s²):";
            lblTurnAccelTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblTurnAccelTitle.Location = new Point(8, cY);
            lblTurnAccelTitle.Size = new Size(125, 20);
            _pnlCommonParams.Controls.Add(lblTurnAccelTitle);

            _numTurnAccel = new NumericUpDown();
            _numTurnAccel.Location = new Point(140, cY - 2);
            _numTurnAccel.Size = new Size(155, 22);
            _numTurnAccel.Minimum = 60;
            _numTurnAccel.Maximum = 1080;
            _numTurnAccel.Increment = 30;
            _numTurnAccel.Value = 360;
            _numTurnAccel.ValueChanged += OnNumTurnAccelValueChanged;
            _pnlCommonParams.Controls.Add(_numTurnAccel);
            cY += 30;

            _btnResetParams = new Button();
            _btnResetParams.Text = "恢复默认参数 (1.5m/s, 1.5m/s², 180°/s, 360°/s²)";
            _btnResetParams.Location = new Point(8, cY);
            _btnResetParams.Size = new Size(304, 28);
            _btnResetParams.Font = new Font("Microsoft YaHei", 8.5f);
            _btnResetParams.Cursor = Cursors.Hand;
            _btnResetParams.Click += delegate { HandleResetParams(); };
            _pnlCommonParams.Controls.Add(_btnResetParams);
            cY += 36;

            _pnlCommonParams.Height = cY;
            _pnlCommonParams.Location = new Point(8, modePanelTop + _pnlSingleMode.Height + 8);
            _pnlCommonParams.ResumeLayout(false);
            _controlPanel.Controls.Add(_pnlCommonParams);

            // 4. 分拣模式专属控制面板 (包含上半部分功能分页与下半部分独立机器人管理)
            BuildSortingModePanel(modePanelTop);
        }

        private void BuildSortingModePanel(int modePanelTop)
        {
            // 构建分拣模式面板：上半部分分功能分页，下半部分独立机器人管理。
            _pnlSortingMode = new Panel();
            _pnlSortingMode.SuspendLayout();
            _pnlSortingMode.Location = new Point(0, modePanelTop);
            _pnlSortingMode.Width = 336;
            _pnlSortingMode.Visible = false;

            // 上半部分：分功能分页 TabControl
            _tabSortingUpper = new TabControl();
            _tabSortingUpper.Location = new Point(8, 0);
            _tabSortingUpper.Size = new Size(322, 330);
            _tabSortingUpper.Font = new Font("Microsoft YaHei", 9f, FontStyle.Bold);
            _tabSortingUpper.ItemSize = new Size(155, 26);
            _tabSortingUpper.SizeMode = TabSizeMode.Fixed;

            // Tab 1: 调度配置
            _tabSortingDispatch = new TabPage("调度配置");
            _tabSortingDispatch.BackColor = Color.White;
            _tabSortingDispatch.Padding = new Padding(6);
            BuildSortingDispatchTabContent();
            _tabSortingUpper.TabPages.Add(_tabSortingDispatch);

            // Tab 2: 运动参数
            _tabSortingDynamics = new TabPage("运动参数");
            _tabSortingDynamics.BackColor = Color.White;
            _tabSortingDynamics.Padding = new Padding(6);
            BuildSortingDynamicsTabContent();
            _tabSortingUpper.TabPages.Add(_tabSortingDynamics);

            _pnlSortingMode.Controls.Add(_tabSortingUpper);

            // 下半部分：单独机器人管理面板
            _pnlSortingBottom = new Panel();
            _pnlSortingBottom.Location = new Point(8, _tabSortingUpper.Bottom + 6);
            _pnlSortingBottom.Size = new Size(322, 330);
            _pnlSortingBottom.BackColor = Color.FromArgb(250, 252, 255);
            _pnlSortingBottom.BorderStyle = BorderStyle.FixedSingle;
            BuildSortingRobotManagementContent();

            _pnlSortingMode.Controls.Add(_pnlSortingBottom);

            _pnlSortingMode.Height = _pnlSortingBottom.Bottom + 8;
            _pnlSortingMode.ResumeLayout(false);
            _controlPanel.Controls.Add(_pnlSortingMode);
        }

        private void BuildSortingDispatchTabContent()
        {
            _tabSortingDispatch.AutoScroll = true;
            _tabSortingDispatch.Padding = new Padding(4);
            int y = 8;

            Label lblSortingCountTitle = new Label();
            lblSortingCountTitle.Text = "机群数量:";
            lblSortingCountTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblSortingCountTitle.Location = new Point(6, y + 2);
            lblSortingCountTitle.Size = new Size(65, 20);
            _tabSortingDispatch.Controls.Add(lblSortingCountTitle);

            _cmbSortingRobotCount = new ComboBox();
            _cmbSortingRobotCount.DropDownStyle = ComboBoxStyle.DropDownList;
            _cmbSortingRobotCount.Font = new Font("Microsoft YaHei", 8.5f);
            _cmbSortingRobotCount.Location = new Point(73, y);
            _cmbSortingRobotCount.Size = new Size(72, 24);
            _cmbSortingRobotCount.Items.AddRange(new object[] { 5, 10, 20, 50, 100, 200 });
            _cmbSortingRobotCount.SelectedItem = 20;
            _cmbSortingRobotCount.SelectedIndexChanged += OnSortingRobotCountSelectedIndexChanged;
            _tabSortingDispatch.Controls.Add(_cmbSortingRobotCount);

            _btnSortingRandomize = new Button();
            _btnSortingRandomize.Text = "随机生成机群与目标";
            _btnSortingRandomize.Location = new Point(149, y - 1);
            _btnSortingRandomize.Size = new Size(147, 26);
            _btnSortingRandomize.BackColor = Color.FromArgb(245, 235, 255);
            _btnSortingRandomize.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            _btnSortingRandomize.ForeColor = Color.FromArgb(120, 50, 180);
            _btnSortingRandomize.Cursor = Cursors.Hand;
            _btnSortingRandomize.Click += delegate { HandleSortingRandomizeRobots(); };
            _tabSortingDispatch.Controls.Add(_btnSortingRandomize);
            y += 30;

            _chkSortingShowTargetLines = new CheckBox();
            _chkSortingShowTargetLines.Text = "目标配对连线";
            _chkSortingShowTargetLines.Font = new Font("Microsoft YaHei", 8.5f);
            _chkSortingShowTargetLines.Checked = false;
            _chkSortingShowTargetLines.Location = new Point(6, y);
            _chkSortingShowTargetLines.Size = new Size(138, 22);
            _chkSortingShowTargetLines.CheckedChanged += delegate
            {
                _chkShowTargetLinesChecked = _chkSortingShowTargetLines.Checked;
                _skiaCanvas?.Invalidate();
            };
            _tabSortingDispatch.Controls.Add(_chkSortingShowTargetLines);
            y += 26;

            _chkSortingEndlessMode = new CheckBox();
            _chkSortingEndlessMode.Text = "持续协同巡航";
            _chkSortingEndlessMode.Font = new Font("Microsoft YaHei", 8.5f);
            _chkSortingEndlessMode.Checked = true;
            _chkSortingEndlessMode.ForeColor = Color.FromArgb(180, 80, 0);
            _chkSortingEndlessMode.Location = new Point(6, 0);
            _chkSortingEndlessMode.Size = new Size(180, 22);
            _chkSortingEndlessMode.CheckedChanged += delegate
            {
                _uiController.SetEndlessMode(_chkSortingEndlessMode.Checked);
            };
            _tabSortingDispatch.Controls.Add(_chkSortingEndlessMode);
            _chkSortingEndlessMode.Visible = false;
            y += 0;

            var lblSortingSimulationSpeed = new Label();
            lblSortingSimulationSpeed.Text = "仿真倍率:";
            lblSortingSimulationSpeed.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblSortingSimulationSpeed.Location = new Point(6, y + 2);
            lblSortingSimulationSpeed.Size = new Size(65, 20);
            _tabSortingDispatch.Controls.Add(lblSortingSimulationSpeed);

            _cmbSortingSimulationSpeed = new ComboBox();
            _cmbSortingSimulationSpeed.DropDownStyle = ComboBoxStyle.DropDownList;
            _cmbSortingSimulationSpeed.Items.AddRange(new object[] { "1×", "2×", "5×" });
            _cmbSortingSimulationSpeed.SelectedIndex = 0;
            _cmbSortingSimulationSpeed.Location = new Point(73, y);
            _cmbSortingSimulationSpeed.Size = new Size(72, 24);
            _cmbSortingSimulationSpeed.SelectedIndexChanged += OnSortingSimulationSpeedSelectedIndexChanged;
            _tabSortingDispatch.Controls.Add(_cmbSortingSimulationSpeed);

            _lblSortingSimulationSpeedStatus = new Label();
            _lblSortingSimulationSpeedStatus.Text = "实际: 1×";
            _lblSortingSimulationSpeedStatus.Font = new Font("Microsoft YaHei", 8f);
            _lblSortingSimulationSpeedStatus.ForeColor = Color.FromArgb(70, 100, 130);
            _lblSortingSimulationSpeedStatus.Location = new Point(154, y + 3);
            _lblSortingSimulationSpeedStatus.Size = new Size(142, 20);
            _lblSortingSimulationSpeedStatus.AutoEllipsis = true;
            _tabSortingDispatch.Controls.Add(_lblSortingSimulationSpeedStatus);
            y += 28;

            _tabSortingDispatch.Controls.Add(CreateHorizontalSeparator(y, 290, 6));
            y += 8;

            Label lblAlgoTitle = new Label();
            lblAlgoTitle.Text = "协同算法:";
            lblAlgoTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblAlgoTitle.Location = new Point(6, y + 2);
            lblAlgoTitle.Size = new Size(65, 20);
            _tabSortingDispatch.Controls.Add(lblAlgoTitle);

            _cmbSortingAlgorithm = new ComboBox();
            _cmbSortingAlgorithm.DropDownStyle = ComboBoxStyle.DropDownList;
            _cmbSortingAlgorithm.Font = new Font("Microsoft YaHei", 8.5f);
            _cmbSortingAlgorithm.Location = new Point(73, y);
            _cmbSortingAlgorithm.Size = new Size(223, 24);
            _cmbSortingAlgorithm.SelectedIndexChanged += OnSortingAlgorithmSelectedIndexChanged;
            _tabSortingDispatch.Controls.Add(_cmbSortingAlgorithm);
            y += 28;

            // ECBS 专属参数
            _pnlSortingEcbsParams = new Panel();
            _pnlSortingEcbsParams.Location = new Point(6, y);
            _pnlSortingEcbsParams.Size = new Size(290, 24);
            _pnlSortingEcbsParams.Visible = true;

            Label lblEcbsW = new Label();
            lblEcbsW.Text = "次优解因子 w:";
            lblEcbsW.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblEcbsW.Location = new Point(0, 2);
            lblEcbsW.Size = new Size(92, 20);
            _pnlSortingEcbsParams.Controls.Add(lblEcbsW);

            _numSortingEcbsW = new NumericUpDown();
            _numSortingEcbsW.Location = new Point(96, 0);
            _numSortingEcbsW.Size = new Size(194, 22);
            _numSortingEcbsW.DecimalPlaces = 2;
            _numSortingEcbsW.Minimum = 1.05m;
            _numSortingEcbsW.Maximum = 2.50m;
            _numSortingEcbsW.Value = 1.30m;
            _numSortingEcbsW.Increment = 0.05m;
            _pnlSortingEcbsParams.Controls.Add(_numSortingEcbsW);
            _tabSortingDispatch.Controls.Add(_pnlSortingEcbsParams);

            // WHCA* 专属参数
            _pnlSortingWhcaParams = new Panel();
            _pnlSortingWhcaParams.Location = new Point(6, y);
            _pnlSortingWhcaParams.Size = new Size(290, 24);
            _pnlSortingWhcaParams.Visible = false;

            Label lblWhcaK = new Label();
            lblWhcaK.Text = "时间窗口 K (步长):";
            lblWhcaK.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblWhcaK.Location = new Point(0, 2);
            lblWhcaK.Size = new Size(110, 20);
            _pnlSortingWhcaParams.Controls.Add(lblWhcaK);

            _numSortingWhcaK = new NumericUpDown();
            _numSortingWhcaK.Location = new Point(116, 0);
            _numSortingWhcaK.Size = new Size(174, 22);
            _numSortingWhcaK.Minimum = 4;
            _numSortingWhcaK.Maximum = 64;
            _numSortingWhcaK.Value = 18;
            _numSortingWhcaK.Increment = 2;
            _pnlSortingWhcaParams.Controls.Add(_numSortingWhcaK);
            _tabSortingDispatch.Controls.Add(_pnlSortingWhcaParams);
            y += 28;

            _tabSortingDispatch.Controls.Add(CreateHorizontalSeparator(y, 290, 6));
            y += 8;

            // 工位作业时间调整组件 (双列紧凑并排)
            Panel pnlStationDurations = new Panel();
            pnlStationDurations.Location = new Point(6, y);
            pnlStationDurations.Size = new Size(290, 24);

            Label lblLoading = new Label();
            lblLoading.Text = "上货(s):";
            lblLoading.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblLoading.Location = new Point(0, 2);
            lblLoading.Size = new Size(54, 20);
            pnlStationDurations.Controls.Add(lblLoading);

            _numSortingLoadingTime = new NumericUpDown();
            _numSortingLoadingTime.Location = new Point(55, 0);
            _numSortingLoadingTime.Size = new Size(82, 22);
            _numSortingLoadingTime.Font = new Font("Microsoft YaHei", 8.5f);
            _numSortingLoadingTime.DecimalPlaces = 1;
            _numSortingLoadingTime.Minimum = 0.0m;
            _numSortingLoadingTime.Maximum = 60.0m;
            _numSortingLoadingTime.Value = 2.0m;
            _numSortingLoadingTime.Increment = 0.5m;
            _numSortingLoadingTime.ValueChanged += OnSortingStationDurationsChanged;
            pnlStationDurations.Controls.Add(_numSortingLoadingTime);

            Label lblUnloading = new Label();
            lblUnloading.Text = "卸货(s):";
            lblUnloading.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblUnloading.Location = new Point(148, 2);
            lblUnloading.Size = new Size(54, 20);
            pnlStationDurations.Controls.Add(lblUnloading);

            _numSortingUnloadingTime = new NumericUpDown();
            _numSortingUnloadingTime.Location = new Point(203, 0);
            _numSortingUnloadingTime.Size = new Size(82, 22);
            _numSortingUnloadingTime.Font = new Font("Microsoft YaHei", 8.5f);
            _numSortingUnloadingTime.DecimalPlaces = 1;
            _numSortingUnloadingTime.Minimum = 0.0m;
            _numSortingUnloadingTime.Maximum = 60.0m;
            _numSortingUnloadingTime.Value = 2.0m;
            _numSortingUnloadingTime.Increment = 0.5m;
            _numSortingUnloadingTime.ValueChanged += OnSortingStationDurationsChanged;
            pnlStationDurations.Controls.Add(_numSortingUnloadingTime);

            _tabSortingDispatch.Controls.Add(pnlStationDurations);
            y += 28;

            _chkSimulationTimeDispatch = new CheckBox();
            _chkSimulationTimeDispatch.Text = "仿真投放";
            _chkSimulationTimeDispatch.Font = new Font("Microsoft YaHei", 8.5f);
            _chkSimulationTimeDispatch.Location = new Point(6, y);
            _chkSimulationTimeDispatch.Size = new Size(80, 22);
            _chkSimulationTimeDispatch.CheckedChanged += OnSimulationTimeDispatchChanged;
            _tabSortingDispatch.Controls.Add(_chkSimulationTimeDispatch);

            var lblSimulationDispatchInterval = new Label();
            lblSimulationDispatchInterval.Text = "间隔：";
            lblSimulationDispatchInterval.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblSimulationDispatchInterval.Location = new Point(86, y + 2);
            lblSimulationDispatchInterval.Size = new Size(46, 20);
            _tabSortingDispatch.Controls.Add(lblSimulationDispatchInterval);

            _numSimulationTimeDispatchInterval = new NumericUpDown();
            _numSimulationTimeDispatchInterval.DecimalPlaces = 1;
            _numSimulationTimeDispatchInterval.Minimum = 0.5m;
            _numSimulationTimeDispatchInterval.Maximum = 60m;
            _numSimulationTimeDispatchInterval.Increment = 0.5m;
            _numSimulationTimeDispatchInterval.Value = 2.5m;
            _numSimulationTimeDispatchInterval.Location = new Point(134, y);
            _numSimulationTimeDispatchInterval.Size = new Size(58, 22);
            _numSimulationTimeDispatchInterval.ValueChanged += OnSimulationTimeDispatchChanged;
            _tabSortingDispatch.Controls.Add(_numSimulationTimeDispatchInterval);

            var lblSimulationDispatchUnit = new Label();
            lblSimulationDispatchUnit.Text = "秒/单";
            lblSimulationDispatchUnit.Font = new Font("Microsoft YaHei", 8.5f);
            lblSimulationDispatchUnit.Location = new Point(198, y + 2);
            lblSimulationDispatchUnit.Size = new Size(48, 20);
            _tabSortingDispatch.Controls.Add(lblSimulationDispatchUnit);
            y += 28;

            _chkSortingEndlessMode.Location = new Point(6, y);
            _chkSortingEndlessMode.Visible = true;
            y += 28;

            _btnSortingConfirmManual = new Button();
            _btnSortingConfirmManual.Text = "手动接管选中小车";
            _btnSortingConfirmManual.Location = new Point(6, y);
            _btnSortingConfirmManual.Size = new Size(142, 26);
            _btnSortingConfirmManual.Font = new Font("Microsoft YaHei", 8f, FontStyle.Bold);
            _btnSortingConfirmManual.BackColor = Color.FromArgb(255, 245, 220);
            _btnSortingConfirmManual.ForeColor = Color.FromArgb(180, 80, 0);
            _btnSortingConfirmManual.Cursor = Cursors.Hand;
            _btnSortingConfirmManual.Click += delegate { HandleConfirmManualControl(); };
            _tabSortingDispatch.Controls.Add(_btnSortingConfirmManual);

            _btnSortingExitManual = new Button();
            _btnSortingExitManual.Text = "退出手动控制";
            _btnSortingExitManual.Location = new Point(154, y);
            _btnSortingExitManual.Size = new Size(142, 26);
            _btnSortingExitManual.Font = new Font("Microsoft YaHei", 8f);
            _btnSortingExitManual.Cursor = Cursors.Hand;
            _btnSortingExitManual.Click += delegate { HandleExitManualControl(); };
            _tabSortingDispatch.Controls.Add(_btnSortingExitManual);
            y += 30;

            _lblSortingInfo = new Label();
            _lblSortingInfo.Text = "机群: 20台 | 目标: 20个 (就绪待命)";
            _lblSortingInfo.Font = new Font("Microsoft YaHei", 8.5f);
            _lblSortingInfo.ForeColor = Color.FromArgb(40, 140, 60);
            _lblSortingInfo.Location = new Point(6, y);
            _lblSortingInfo.Size = new Size(290, 32);
            _tabSortingDispatch.Controls.Add(_lblSortingInfo);
        }

        private void BuildSortingDynamicsTabContent()
        {
            // 在运动参数主选项卡内提供子分页 (线运动与角运动)，彻底消除组件堆叠与遮挡
            _tabSortingDynamics.Controls.Clear();
            _tabSortingDynamics.Padding = new Padding(2);

            _tabDynamicsSub = new TabControl();
            _tabDynamicsSub.Dock = DockStyle.Fill;
            _tabDynamicsSub.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            _tabDynamicsSub.ItemSize = new Size(140, 24);
            _tabDynamicsSub.SizeMode = TabSizeMode.Fixed;

            // 1. 线运动子分页 (最大速度、加速度与路径显示)
            _pageLinearDynamics = new TabPage("线运动 (速度/加速度)");
            _pageLinearDynamics.BackColor = Color.White;
            _pageLinearDynamics.AutoScroll = true;
            _pageLinearDynamics.Padding = new Padding(6);

            _chkSortingShowPath = new CheckBox();
            _chkSortingShowPath.Text = "开启路径可视化轨迹";
            _chkSortingShowPath.Font = new Font("Microsoft YaHei", 8.5f);
            _chkSortingShowPath.Checked = true;
            _chkSortingShowPath.Location = new Point(8, 8);
            _chkSortingShowPath.Size = new Size(285, 22);
            _chkSortingShowPath.CheckedChanged += delegate
            {
                _chkShowPathChecked = _chkSortingShowPath.Checked;
                if (_chkShowPath != null && _chkShowPath.Checked != _chkSortingShowPath.Checked)
                {
                    _chkShowPath.Checked = _chkSortingShowPath.Checked;
                }
                _skiaCanvas?.Invalidate();
            };
            _pageLinearDynamics.Controls.Add(_chkSortingShowPath);

            Label lblSpeedTitle = new Label();
            lblSpeedTitle.Text = "最大速度 (m/s):";
            lblSpeedTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblSpeedTitle.Location = new Point(8, 36);
            lblSpeedTitle.Size = new Size(125, 22);
            _pageLinearDynamics.Controls.Add(lblSpeedTitle);

            _numSortingSpeed = new NumericUpDown();
            _numSortingSpeed.Location = new Point(140, 34);
            _numSortingSpeed.Size = new Size(150, 22);
            _numSortingSpeed.DecimalPlaces = 2;
            _numSortingSpeed.Increment = 0.1m;
            _numSortingSpeed.Minimum = 0.20m;
            _numSortingSpeed.Maximum = 4.00m;
            _numSortingSpeed.Value = 1.50m;
            _numSortingSpeed.ValueChanged += OnNumSortingSpeedValueChanged;
            _pageLinearDynamics.Controls.Add(_numSortingSpeed);

            _trackSortingSpeed = new TrackBar();
            _trackSortingSpeed.Location = new Point(4, 60);
            _trackSortingSpeed.Size = new Size(292, 45);
            _trackSortingSpeed.Minimum = 20;
            _trackSortingSpeed.Maximum = 400;
            _trackSortingSpeed.TickFrequency = 40;
            _trackSortingSpeed.Value = 150;
            _trackSortingSpeed.Scroll += OnTrackSortingSpeedScroll;
            _pageLinearDynamics.Controls.Add(_trackSortingSpeed);

            Label lblAccelTitle = new Label();
            lblAccelTitle.Text = "加速度 (m/s²):";
            lblAccelTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblAccelTitle.Location = new Point(8, 114);
            lblAccelTitle.Size = new Size(125, 22);
            _pageLinearDynamics.Controls.Add(lblAccelTitle);

            _numSortingAccel = new NumericUpDown();
            _numSortingAccel.Location = new Point(140, 112);
            _numSortingAccel.Size = new Size(150, 22);
            _numSortingAccel.DecimalPlaces = 2;
            _numSortingAccel.Increment = 0.2m;
            _numSortingAccel.Minimum = 0.20m;
            _numSortingAccel.Maximum = 6.00m;
            _numSortingAccel.Value = 1.50m;
            _numSortingAccel.ValueChanged += OnNumSortingAccelValueChanged;
            _pageLinearDynamics.Controls.Add(_numSortingAccel);

            _trackSortingAccel = new TrackBar();
            _trackSortingAccel.Location = new Point(4, 138);
            _trackSortingAccel.Size = new Size(292, 45);
            _trackSortingAccel.Minimum = 20;
            _trackSortingAccel.Maximum = 600;
            _trackSortingAccel.TickFrequency = 60;
            _trackSortingAccel.Value = 150;
            _trackSortingAccel.Scroll += OnTrackSortingAccelScroll;
            _pageLinearDynamics.Controls.Add(_trackSortingAccel);

            _btnSortingResetLinear = new Button();
            _btnSortingResetLinear.Text = "恢复默认线运动参数 (1.5m/s, 1.5m/s²)";
            _btnSortingResetLinear.Location = new Point(6, 192);
            _btnSortingResetLinear.Size = new Size(288, 28);
            _btnSortingResetLinear.Font = new Font("Microsoft YaHei", 8.5f);
            _btnSortingResetLinear.Cursor = Cursors.Hand;
            _btnSortingResetLinear.Click += delegate { HandleSortingResetLinearParams(); };
            _pageLinearDynamics.Controls.Add(_btnSortingResetLinear);

            // 2. 角运动子分页 (角速度与角加速度)
            _pageAngularDynamics = new TabPage("角运动 (转向/角加速度)");
            _pageAngularDynamics.BackColor = Color.White;
            _pageAngularDynamics.AutoScroll = true;
            _pageAngularDynamics.Padding = new Padding(6);

            Label lblTurnSpeedTitle = new Label();
            lblTurnSpeedTitle.Text = "角速度 (°/s):";
            lblTurnSpeedTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblTurnSpeedTitle.Location = new Point(8, 12);
            lblTurnSpeedTitle.Size = new Size(125, 22);
            _pageAngularDynamics.Controls.Add(lblTurnSpeedTitle);

            _numSortingTurnSpeed = new NumericUpDown();
            _numSortingTurnSpeed.Location = new Point(140, 10);
            _numSortingTurnSpeed.Size = new Size(150, 22);
            _numSortingTurnSpeed.Minimum = 30;
            _numSortingTurnSpeed.Maximum = 360;
            _numSortingTurnSpeed.Increment = 15;
            _numSortingTurnSpeed.Value = 180;
            _numSortingTurnSpeed.ValueChanged += OnNumSortingTurnSpeedValueChanged;
            _pageAngularDynamics.Controls.Add(_numSortingTurnSpeed);

            _trackSortingTurnSpeed = new TrackBar();
            _trackSortingTurnSpeed.Location = new Point(4, 36);
            _trackSortingTurnSpeed.Size = new Size(292, 45);
            _trackSortingTurnSpeed.Minimum = 30;
            _trackSortingTurnSpeed.Maximum = 360;
            _trackSortingTurnSpeed.TickFrequency = 30;
            _trackSortingTurnSpeed.Value = 180;
            _trackSortingTurnSpeed.Scroll += OnTrackSortingTurnSpeedScroll;
            _pageAngularDynamics.Controls.Add(_trackSortingTurnSpeed);

            Label lblTurnAccelTitle = new Label();
            lblTurnAccelTitle.Text = "角加速度 (°/s²):";
            lblTurnAccelTitle.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            lblTurnAccelTitle.Location = new Point(8, 90);
            lblTurnAccelTitle.Size = new Size(125, 22);
            _pageAngularDynamics.Controls.Add(lblTurnAccelTitle);

            _numSortingTurnAccel = new NumericUpDown();
            _numSortingTurnAccel.Location = new Point(140, 88);
            _numSortingTurnAccel.Size = new Size(150, 22);
            _numSortingTurnAccel.Minimum = 60;
            _numSortingTurnAccel.Maximum = 1080;
            _numSortingTurnAccel.Increment = 30;
            _numSortingTurnAccel.Value = 360;
            _numSortingTurnAccel.ValueChanged += OnNumSortingTurnAccelValueChanged;
            _pageAngularDynamics.Controls.Add(_numSortingTurnAccel);

            _trackSortingTurnAccel = new TrackBar();
            _trackSortingTurnAccel.Location = new Point(4, 114);
            _trackSortingTurnAccel.Size = new Size(292, 45);
            _trackSortingTurnAccel.Minimum = 60;
            _trackSortingTurnAccel.Maximum = 1080;
            _trackSortingTurnAccel.TickFrequency = 120;
            _trackSortingTurnAccel.Value = 360;
            _trackSortingTurnAccel.Scroll += OnTrackSortingTurnAccelScroll;
            _pageAngularDynamics.Controls.Add(_trackSortingTurnAccel);

            _btnSortingResetAngular = new Button();
            _btnSortingResetAngular.Text = "恢复默认转向参数 (180°/s, 360°/s²)";
            _btnSortingResetAngular.Location = new Point(6, 172);
            _btnSortingResetAngular.Size = new Size(288, 28);
            _btnSortingResetAngular.Font = new Font("Microsoft YaHei", 8.5f);
            _btnSortingResetAngular.Cursor = Cursors.Hand;
            _btnSortingResetAngular.Click += delegate { HandleSortingResetAngularParams(); };
            _pageAngularDynamics.Controls.Add(_btnSortingResetAngular);

            _tabDynamicsSub.TabPages.Add(_pageLinearDynamics);
            _tabDynamicsSub.TabPages.Add(_pageAngularDynamics);
            _tabSortingDynamics.Controls.Add(_tabDynamicsSub);
        }

        private void BuildSortingRobotManagementContent()
        {
            int y = 4;
            Label lblMgmtTitle = new Label();
            lblMgmtTitle.Text = "🤖 机器人管理与状态列表";
            lblMgmtTitle.Font = new Font("Microsoft YaHei", 9f, FontStyle.Bold);
            lblMgmtTitle.ForeColor = Color.FromArgb(25, 45, 70);
            lblMgmtTitle.Location = new Point(6, y);
            lblMgmtTitle.Size = new Size(308, 20);
            _pnlSortingBottom.Controls.Add(lblMgmtTitle);
            y += 22;

            // 按钮操作行 1：添加与删除机器人
            _btnAddRobot = new Button();
            _btnAddRobot.Text = "➕ 添加机器人";
            _btnAddRobot.Location = new Point(6, y);
            _btnAddRobot.Size = new Size(148, 28);
            _btnAddRobot.BackColor = Color.FromArgb(235, 250, 240);
            _btnAddRobot.ForeColor = Color.FromArgb(20, 120, 60);
            _btnAddRobot.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            _btnAddRobot.FlatStyle = FlatStyle.Flat;
            _btnAddRobot.FlatAppearance.BorderColor = Color.FromArgb(140, 210, 170);
            _btnAddRobot.Cursor = Cursors.Hand;
            _btnAddRobot.Click += delegate { HandleAddRobot(); };
            _pnlSortingBottom.Controls.Add(_btnAddRobot);

            _btnDeleteRobot = new Button();
            _btnDeleteRobot.Text = "🗑️ 删除机器人";
            _btnDeleteRobot.Location = new Point(160, y);
            _btnDeleteRobot.Size = new Size(148, 28);
            _btnDeleteRobot.BackColor = Color.FromArgb(255, 240, 240);
            _btnDeleteRobot.ForeColor = Color.FromArgb(190, 40, 40);
            _btnDeleteRobot.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            _btnDeleteRobot.FlatStyle = FlatStyle.Flat;
            _btnDeleteRobot.FlatAppearance.BorderColor = Color.FromArgb(230, 160, 160);
            _btnDeleteRobot.Cursor = Cursors.Hand;
            _btnDeleteRobot.Click += delegate { HandleDeleteRobot(); };
            _pnlSortingBottom.Controls.Add(_btnDeleteRobot);
            y += 32;

            // 按钮操作行 2：启动与停止
            _btnStartSorting = new Button();
            _btnStartSorting.Text = "▶ 启动分拣调度";
            _btnStartSorting.Location = new Point(6, y);
            _btnStartSorting.Size = new Size(148, 28);
            _btnStartSorting.BackColor = Color.FromArgb(230, 245, 255);
            _btnStartSorting.ForeColor = Color.FromArgb(0, 100, 200);
            _btnStartSorting.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            _btnStartSorting.FlatStyle = FlatStyle.Flat;
            _btnStartSorting.FlatAppearance.BorderColor = Color.FromArgb(140, 190, 240);
            _btnStartSorting.Cursor = Cursors.Hand;
            _btnStartSorting.Click += delegate { HandleStartSortingNavigation(); };
            _pnlSortingBottom.Controls.Add(_btnStartSorting);

            _btnStopSorting = new Button();
            _btnStopSorting.Text = "⏹ 停止分拣";
            _btnStopSorting.Location = new Point(160, y);
            _btnStopSorting.Size = new Size(148, 28);
            _btnStopSorting.BackColor = Color.FromArgb(250, 245, 240);
            _btnStopSorting.ForeColor = Color.FromArgb(180, 80, 0);
            _btnStopSorting.Font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold);
            _btnStopSorting.FlatStyle = FlatStyle.Flat;
            _btnStopSorting.FlatAppearance.BorderColor = Color.FromArgb(220, 180, 140);
            _btnStopSorting.Cursor = Cursors.Hand;
            _btnStopSorting.Click += delegate { HandleStopSortingNavigation(); };
            _pnlSortingBottom.Controls.Add(_btnStopSorting);
            y += 32;

            Panel sep = new Panel();
            sep.Location = new Point(6, y);
            sep.Size = new Size(302, 1);
            sep.BackColor = Color.FromArgb(215, 225, 235);
            _pnlSortingBottom.Controls.Add(sep);
            y += 4;

            // 下半部分采用双分页 TabControl: 机器人机群 vs 分拣任务池
            _tabSortingBottom = new TabControl();
            _tabSortingBottom.Location = new Point(4, y);
            _tabSortingBottom.Size = new Size(310, _pnlSortingBottom.ClientSize.Height - y - 4);
            _tabSortingBottom.Anchor = AnchorStyles.Top | AnchorStyles.Bottom | AnchorStyles.Left | AnchorStyles.Right;
            _tabSortingBottom.Font = new Font("Microsoft YaHei", 8.5f);

            _tabSortingRobots = new TabPage("🤖 机群状态");
            _tabSortingRobots.BackColor = Color.White;
            _tabSortingTasks = new TabPage("📋 任务看板");
            _tabSortingTasks.BackColor = Color.White;

            // 1. 机器人状态列表表格
            _gridRobotStatus = new DataGridView();
            _gridRobotStatus.Dock = DockStyle.Fill;
            _gridRobotStatus.BackgroundColor = Color.White;
            _gridRobotStatus.BorderStyle = BorderStyle.None;
            _gridRobotStatus.RowHeadersVisible = false;
            _gridRobotStatus.AllowUserToAddRows = false;
            _gridRobotStatus.AllowUserToDeleteRows = false;
            _gridRobotStatus.AllowUserToResizeRows = false;
            _gridRobotStatus.ReadOnly = true;
            _gridRobotStatus.SelectionMode = DataGridViewSelectionMode.FullRowSelect;
            _gridRobotStatus.MultiSelect = false;
            _gridRobotStatus.Font = new Font("Microsoft YaHei", 8f);
            _gridRobotStatus.ColumnHeadersDefaultCellStyle.Font = new Font("Microsoft YaHei", 8f, FontStyle.Bold);
            _gridRobotStatus.ColumnHeadersDefaultCellStyle.BackColor = Color.FromArgb(240, 244, 250);
            _gridRobotStatus.ColumnHeadersDefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
            _gridRobotStatus.EnableHeadersVisualStyles = false;
            _gridRobotStatus.RowTemplate.Height = 22;
            _gridRobotStatus.AlternatingRowsDefaultCellStyle.BackColor = Color.FromArgb(248, 251, 255);
            _gridRobotStatus.DefaultCellStyle.SelectionBackColor = Color.FromArgb(205, 230, 255);
            _gridRobotStatus.DefaultCellStyle.SelectionForeColor = Color.FromArgb(20, 35, 60);

            var colId = new DataGridViewTextBoxColumn { HeaderText = "编号", Width = 45, SortMode = DataGridViewColumnSortMode.NotSortable };
            colId.DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
            var colStatus = new DataGridViewTextBoxColumn { HeaderText = "状态", Width = 60, SortMode = DataGridViewColumnSortMode.NotSortable };
            colStatus.DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
            var colPos = new DataGridViewTextBoxColumn { HeaderText = "位置", Width = 65, SortMode = DataGridViewColumnSortMode.NotSortable };
            colPos.DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
            var colTarget = new DataGridViewTextBoxColumn { HeaderText = "目标", Width = 65, SortMode = DataGridViewColumnSortMode.NotSortable };
            colTarget.DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
            var colBattery = new DataGridViewTextBoxColumn { HeaderText = "电量", Width = 50, SortMode = DataGridViewColumnSortMode.NotSortable };
            colBattery.DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;

            _gridRobotStatus.Columns.AddRange(colId, colStatus, colPos, colTarget, colBattery);
            _gridRobotStatus.SelectionChanged += OnGridRobotStatusSelectionChanged;
            _tabSortingRobots.Controls.Add(_gridRobotStatus);

            // 2. 分拣任务池看板
            Panel pnlTaskToolbar = new Panel();
            pnlTaskToolbar.Dock = DockStyle.Top;
            pnlTaskToolbar.Height = 32;
            pnlTaskToolbar.BackColor = Color.FromArgb(248, 250, 253);

            _btnGenerateTask = new Button();
            _btnGenerateTask.Text = "➕ 派发分拣任务";
            _btnGenerateTask.Location = new Point(4, 2);
            _btnGenerateTask.Size = new Size(142, 26);
            _btnGenerateTask.BackColor = Color.FromArgb(235, 250, 240);
            _btnGenerateTask.ForeColor = Color.FromArgb(20, 120, 60);
            _btnGenerateTask.Font = new Font("Microsoft YaHei", 8f, FontStyle.Bold);
            _btnGenerateTask.FlatStyle = FlatStyle.Flat;
            _btnGenerateTask.FlatAppearance.BorderColor = Color.FromArgb(140, 210, 170);
            _btnGenerateTask.Cursor = Cursors.Hand;
            _btnGenerateTask.Click += delegate { HandleGenerateSortingTask(); };
            pnlTaskToolbar.Controls.Add(_btnGenerateTask);

            _btnClearCompletedTasks = new Button();
            _btnClearCompletedTasks.Text = "🧹 清理已完成";
            _btnClearCompletedTasks.Location = new Point(152, 2);
            _btnClearCompletedTasks.Size = new Size(142, 26);
            _btnClearCompletedTasks.BackColor = Color.FromArgb(245, 245, 245);
            _btnClearCompletedTasks.ForeColor = Color.FromArgb(80, 90, 100);
            _btnClearCompletedTasks.Font = new Font("Microsoft YaHei", 8f, FontStyle.Bold);
            _btnClearCompletedTasks.FlatStyle = FlatStyle.Flat;
            _btnClearCompletedTasks.FlatAppearance.BorderColor = Color.FromArgb(200, 205, 215);
            _btnClearCompletedTasks.Cursor = Cursors.Hand;
            _btnClearCompletedTasks.Click += delegate { HandleClearCompletedSortingTasks(); };
            pnlTaskToolbar.Controls.Add(_btnClearCompletedTasks);

            _gridSortingTasks = new DataGridView();
            _gridSortingTasks.Dock = DockStyle.Fill;
            _gridSortingTasks.BackgroundColor = Color.White;
            _gridSortingTasks.BorderStyle = BorderStyle.None;
            _gridSortingTasks.RowHeadersVisible = false;
            _gridSortingTasks.AllowUserToAddRows = false;
            _gridSortingTasks.AllowUserToDeleteRows = false;
            _gridSortingTasks.AllowUserToResizeRows = false;
            _gridSortingTasks.ReadOnly = true;
            _gridSortingTasks.SelectionMode = DataGridViewSelectionMode.FullRowSelect;
            _gridSortingTasks.MultiSelect = false;
            _gridSortingTasks.Font = new Font("Microsoft YaHei", 8f);
            _gridSortingTasks.ColumnHeadersDefaultCellStyle.Font = new Font("Microsoft YaHei", 8f, FontStyle.Bold);
            _gridSortingTasks.ColumnHeadersDefaultCellStyle.BackColor = Color.FromArgb(240, 244, 250);
            _gridSortingTasks.ColumnHeadersDefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
            _gridSortingTasks.EnableHeadersVisualStyles = false;
            _gridSortingTasks.RowTemplate.Height = 22;
            _gridSortingTasks.AlternatingRowsDefaultCellStyle.BackColor = Color.FromArgb(248, 251, 255);
            _gridSortingTasks.DefaultCellStyle.SelectionBackColor = Color.FromArgb(205, 230, 255);
            _gridSortingTasks.DefaultCellStyle.SelectionForeColor = Color.FromArgb(20, 35, 60);

            var colTaskId = new DataGridViewTextBoxColumn { HeaderText = "任务ID", Width = 90, SortMode = DataGridViewColumnSortMode.NotSortable };
            colTaskId.DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
            var colTaskRobot = new DataGridViewTextBoxColumn { HeaderText = "车号", Width = 42, SortMode = DataGridViewColumnSortMode.NotSortable };
            colTaskRobot.DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
            var colTaskCargo = new DataGridViewTextBoxColumn { HeaderText = "品类", Width = 55, SortMode = DataGridViewColumnSortMode.NotSortable };
            colTaskCargo.DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
            var colTaskPick = new DataGridViewTextBoxColumn { HeaderText = "上货", Width = 55, SortMode = DataGridViewColumnSortMode.NotSortable };
            colTaskPick.DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
            var colTaskDrop = new DataGridViewTextBoxColumn { HeaderText = "卸货", Width = 55, SortMode = DataGridViewColumnSortMode.NotSortable };
            colTaskDrop.DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;
            var colTaskStatus = new DataGridViewTextBoxColumn { HeaderText = "状态", Width = 85, SortMode = DataGridViewColumnSortMode.NotSortable };
            colTaskStatus.DefaultCellStyle.Alignment = DataGridViewContentAlignment.MiddleCenter;

            _gridSortingTasks.Columns.AddRange(colTaskId, colTaskRobot, colTaskCargo, colTaskPick, colTaskDrop, colTaskStatus);

            // 必须先加 Top 工具栏，再加 Fill 表格控件，确保表格不会被工具栏遮挡
            _tabSortingTasks.Controls.Add(pnlTaskToolbar);
            _tabSortingTasks.Controls.Add(_gridSortingTasks);
            _gridSortingTasks.BringToFront();

            _tabSortingBottom.TabPages.Add(_tabSortingRobots);
            _tabSortingBottom.TabPages.Add(_tabSortingTasks);
            _tabSortingBottom.SelectedIndexChanged += (s, e) =>
            {
                if (_tabSortingBottom.SelectedTab == _tabSortingTasks)
                {
                    UpdateSortingTaskList(true);
                }
                else
                {
                    UpdateRobotStatusList(true);
                }
            };
            _pnlSortingBottom.Controls.Add(_tabSortingBottom);
        }

        private Panel CreateHorizontalSeparator(int top, int width = 310, int left = 14)
        {
            // 创建统一风格的水平分割线控件。
            // top: 控件距离容器顶部的 Y 轴像素坐标；width: 分割线宽度；left: 左侧起始 X 坐标。
            Panel line = new Panel();
            line.Size = new Size(width, 1);
            line.Location = new Point(left, top);
            line.BackColor = Color.FromArgb(225, 230, 235);
            return line;
        }

        private void SetGuiPanelMinimized(bool minimized)
        {
            // 切换右侧控制面板的折叠收起与展开状态。
            // minimized: 是否收起控制面板。
            _isGuiPanelMinimized = minimized;
            _controlPanel.SuspendLayout();

            if (_isGuiPanelMinimized)
            {
                _controlPanel.AutoScroll = false;
                foreach (Control ctrl in _controlPanel.Controls)
                {
                    if (ctrl != _pnlMinimizedGuiBar)
                    {
                        ctrl.Visible = false;
                    }
                }
                _pnlMinimizedGuiBar.Visible = true;
                _controlPanel.Width = ControlPanelMinimizedWidth;
                _pnlMinimizedGuiBar.Invalidate();
            }
            else
            {
                _pnlMinimizedGuiBar.Visible = false;
                _controlPanel.Width = ControlPanelNormalWidth;
                _controlPanel.AutoScroll = true;

                foreach (Control ctrl in _controlPanel.Controls)
                {
                    if (ctrl != _pnlMinimizedGuiBar)
                    {
                        ctrl.Visible = true;
                    }
                }
            }

            _controlPanel.ResumeLayout(true);
            _skiaCanvas?.Invalidate();
        }

        private void OnMinimizedGuiBarPaint(object sender, PaintEventArgs e)
        {
            // 竖向高保真绘制折叠栏居中标题文本。
            // sender: 触发绘图事件的面板控件; e: 包含目标 GDI 设备上下文的绘图事件参数。
            e.Graphics.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;

            string title = "参数调节与寻路控制";
            using (var font = new Font("Microsoft YaHei", 8.5f, FontStyle.Bold))
            using (var brush = new SolidBrush(Color.FromArgb(60, 80, 105)))
            {
                float startY = 40f;
                float stepY = 21f;
                float panelW = _pnlMinimizedGuiBar.Width;

                for (int i = 0; i < title.Length; i++)
                {
                    string ch = title[i].ToString();
                    SizeF sz = e.Graphics.MeasureString(ch, font);
                    float x = (panelW - sz.Width) * 0.5f;
                    float y = startY + i * stepY;
                    e.Graphics.DrawString(ch, font, brush, x, y);
                }
            }
        }

        private void UpdateModeControlsLayout()
        {
            // 动态调整单机、多机与分拣专有面板显隐及通用参数区纵向布局。
            bool isSingle = (_uiController.CurrentMode == SimulationMode.SingleRobot);
            bool isMulti = (_uiController.CurrentMode == SimulationMode.MultiRobot);
            bool isSorting = (_uiController.CurrentMode == SimulationMode.Sorting);

            if (_pnlSingleMode != null) _pnlSingleMode.Visible = isSingle;
            if (_pnlMultiMode != null) _pnlMultiMode.Visible = isMulti;
            if (_pnlSortingMode != null) _pnlSortingMode.Visible = isSorting;
            if (_pnlCommonParams != null) _pnlCommonParams.Visible = !isSorting;

            if (_pnlCommonParams != null && !isSorting)
            {
                int nextY = isSingle
                    ? (_pnlSingleMode != null ? _pnlSingleMode.Bottom + 6 : 400)
                    : (_pnlMultiMode != null ? _pnlMultiMode.Bottom + 6 : 300);
                _pnlCommonParams.Top = nextY;
                _pnlCommonParams.Left = 8;
                _pnlCommonParams.Width = 322;
            }

            if (isSorting)
            {
                UpdateSortingModeLayout();
                UpdateRobotStatusList(true);
            }
        }

        private void UpdateSortingAlgoParamsVisibility()
        {
            // 动态显隐分拣模式调度算法专属参数微调面板并自适应流式排版。
            if (_cmbSortingAlgorithm == null || _pnlSortingMode == null) return;

            string selectedId = (_cmbSortingAlgorithm.SelectedItem as IMultiAgentPathPlanner)?.Id ?? string.Empty;
            bool isEcbs = string.Equals(selectedId, "ECBS", StringComparison.OrdinalIgnoreCase);
            bool isWhca = string.Equals(selectedId, "WHCAStar", StringComparison.OrdinalIgnoreCase);

            if (_pnlSortingEcbsParams != null) _pnlSortingEcbsParams.Visible = isEcbs;
            if (_pnlSortingWhcaParams != null) _pnlSortingWhcaParams.Visible = isWhca;

            int currentY = _cmbSortingAlgorithm.Bottom + 6;
            if (isEcbs && _pnlSortingEcbsParams != null)
            {
                _pnlSortingEcbsParams.Top = currentY;
                currentY = _pnlSortingEcbsParams.Bottom + 6;
            }
            else if (isWhca && _pnlSortingWhcaParams != null)
            {
                _pnlSortingWhcaParams.Top = currentY;
                currentY = _pnlSortingWhcaParams.Bottom + 6;
            }

            // 两种算法参数面板高度一致，后续控件保持创建时的固定位置以避免覆盖投放与巡航控件。
        }

        private void UpdateSortingModeLayout()
        {
            // 根据右侧面板当前高度自适应排版分拣模式上下区域。
            if (_pnlSortingMode == null || _controlPanel == null) return;
            int modePanelTop = _pnlSortingMode.Top;
            int availableHeight = Math.Max(580, _controlPanel.ClientSize.Height - modePanelTop - 12);
            _pnlSortingMode.Height = availableHeight;
            if (_tabSortingUpper != null && _pnlSortingBottom != null)
            {
                _pnlSortingBottom.Top = _tabSortingUpper.Bottom + 6;
                _pnlSortingBottom.Height = Math.Max(240, availableHeight - _pnlSortingBottom.Top);
            }
        }

        private double _lastRobotListUpdateSeconds = -1.0;

        private void UpdateRobotStatusList(bool force = false)
        {
            // 刷新分拣模式下半部分机器人状态列表 (引入 0.25 秒平滑节流，彻底消灭 UI 消息循环高频卡顿)。
            if (_uiController == null || _uiController.CurrentMode != SimulationMode.Sorting) return;
            if (_gridRobotStatus == null || !_gridRobotStatus.Visible) return;

            double nowSeconds = _stopwatch?.Elapsed.TotalSeconds ?? 0.0;
            if (!force && _lastRobotListUpdateSeconds >= 0 && (nowSeconds - _lastRobotListUpdateSeconds) < 0.25)
            {
                return;
            }
            _lastRobotListUpdateSeconds = nowSeconds;

            var robots = _app.Robots;
            var multiTargets = _uiController.MultiTargets;

            // 保持状态信息标签与多机状态同步
            if (_lblSortingInfo != null && _lblMultiInfo != null && !string.IsNullOrEmpty(_lblMultiInfo.Text))
            {
                _lblSortingInfo.Text = _lblMultiInfo.Text;
                _lblSortingInfo.ForeColor = _lblMultiInfo.ForeColor;
            }

            int? selectedId = _uiController.SelectedRobotId;

            if (_gridRobotStatus.Rows.Count != robots.Count)
            {
                _isUpdatingGridSelection = true;
                _gridRobotStatus.SuspendLayout();
                _gridRobotStatus.Rows.Clear();
                for (int i = 0; i < robots.Count; i++)
                {
                    var r = robots[i];
                    string targetStr = GetRobotTargetText(r, i, multiTargets);
                    int rowIndex = _gridRobotStatus.Rows.Add(
                        $"#{r.Id}",
                        GetRobotStatusText(r),
                        $"({r.GridPosition.X},{r.GridPosition.Y})",
                        targetStr,
                        $"{r.BatteryPercentage:F0}%");
                    _gridRobotStatus.Rows[rowIndex].Tag = r.Id;
                    if (selectedId.HasValue && r.Id == selectedId.Value)
                    {
                        _gridRobotStatus.Rows[rowIndex].Selected = true;
                    }
                }
                _gridRobotStatus.ResumeLayout();
                _isUpdatingGridSelection = false;
            }
            else
            {
                for (int i = 0; i < robots.Count; i++)
                {
                    var r = robots[i];
                    var row = _gridRobotStatus.Rows[i];
                    row.Cells[0].Value = $"#{r.Id}";
                    row.Cells[1].Value = GetRobotStatusText(r);
                    row.Cells[2].Value = $"({r.GridPosition.X},{r.GridPosition.Y})";
                    row.Cells[3].Value = GetRobotTargetText(r, i, multiTargets);
                    row.Cells[4].Value = $"{r.BatteryPercentage:F0}%";
                    row.Tag = r.Id;
                }

                // 同步外部（例如点击视口中机器人）产生的选中变化
                if (selectedId.HasValue)
                {
                    bool hasMatchingRowSelected = false;
                    if (_gridRobotStatus.SelectedRows.Count > 0 && _gridRobotStatus.SelectedRows[0].Tag is int curId && curId == selectedId.Value)
                    {
                        hasMatchingRowSelected = true;
                    }
                    if (!hasMatchingRowSelected)
                    {
                        _isUpdatingGridSelection = true;
                        _gridRobotStatus.ClearSelection();
                        for (int i = 0; i < _gridRobotStatus.Rows.Count; i++)
                        {
                            if (_gridRobotStatus.Rows[i].Tag is int id && id == selectedId.Value)
                            {
                                _gridRobotStatus.Rows[i].Selected = true;
                                break;
                            }
                        }
                        _isUpdatingGridSelection = false;
                    }
                }
                else
                {
                    if (_gridRobotStatus.SelectedRows.Count > 0)
                    {
                        _isUpdatingGridSelection = true;
                        _gridRobotStatus.ClearSelection();
                        _isUpdatingGridSelection = false;
                    }
                }
            }
        }

        private double _lastTaskBoardUpdateSeconds = -1.0;

        private void UpdateSortingTaskList(bool force = false)
        {
            // 刷新分拣模式任务池看板列表数据 (每 1 秒定时刷新一次，支持 force 强制立即刷新)。
            if (_uiController == null || _uiController.CurrentMode != SimulationMode.Sorting) return;
            if (_gridSortingTasks == null || _tabSortingBottom == null) return;
            if (_tabSortingBottom.SelectedTab != _tabSortingTasks) return;

            double nowSeconds = _stopwatch?.Elapsed.TotalSeconds ?? 0.0;
            if (!force && _lastTaskBoardUpdateSeconds >= 0 && (nowSeconds - _lastTaskBoardUpdateSeconds) < 1.0)
            {
                return;
            }
            _lastTaskBoardUpdateSeconds = nowSeconds;

            var snapshots = _uiController.SortingTaskManager?.GetSnapshots();
            if (snapshots == null) return;

            if (_gridSortingTasks.Rows.Count != snapshots.Count)
            {
                _gridSortingTasks.SuspendLayout();
                _gridSortingTasks.Rows.Clear();
                foreach (var s in snapshots)
                {
                    string displayId = !string.IsNullOrWhiteSpace(s.ExternalTaskId) ? s.ExternalTaskId : $"#{s.TaskId}";
                    _gridSortingTasks.Rows.Add(
                        displayId,
                        s.AssignedRobotId.HasValue ? $"#{s.AssignedRobotId.Value}" : "排队中",
                        FormatCargoTypeText(s.Cargo),
                        s.PickStationName ?? "-",
                        s.DropStationName ?? "-",
                        FormatSortingTaskStatusText(s));
                }
                _gridSortingTasks.ResumeLayout();
            }
            else
            {
                for (int i = 0; i < snapshots.Count; i++)
                {
                    var s = snapshots[i];
                    var row = _gridSortingTasks.Rows[i];
                    string displayId = !string.IsNullOrWhiteSpace(s.ExternalTaskId) ? s.ExternalTaskId : $"#{s.TaskId}";
                    row.Cells[0].Value = displayId;
                    row.Cells[1].Value = s.AssignedRobotId.HasValue ? $"#{s.AssignedRobotId.Value}" : "排队中";
                    row.Cells[2].Value = FormatCargoTypeText(s.Cargo);
                    row.Cells[3].Value = s.PickStationName ?? "-";
                    row.Cells[4].Value = s.DropStationName ?? "-";
                    row.Cells[5].Value = FormatSortingTaskStatusText(s);
                }
            }
        }

        private static string FormatCargoTypeText(CargoType cargo)
        {
            // 获取货物种类的中文友好展示名称。
            // cargo: 货物种类枚举值。
            return cargo switch
            {
                CargoType.StandardBox => "标准箱",
                CargoType.Fragile => "易碎品",
                CargoType.ColdChain => "冷链品",
                CargoType.HeavyDuty => "重载包",
                CargoType.SmallParcel => "快件包",
                _ => "标准箱"
            };
        }

        private static string FormatSortingTaskStatusText(SortingTaskSnapshot s)
        {
            // 格式化分拣任务状态及当前停留作业进度描述。
            // s: 分拣任务只读快照。
            if (s == null) return "-";
            return s.Status switch
            {
                SortingTaskStatus.Pending => "排队中",
                SortingTaskStatus.MovingToWait => "进站中",
                SortingTaskStatus.MovingToPick => "前往上货",
                SortingTaskStatus.Loading => $"上货中({s.CurrentStationTimer:F1}s)",
                SortingTaskStatus.MovingToDrop => "送货中",
                SortingTaskStatus.Unloading => $"卸货中({s.CurrentStationTimer:F1}s)",
                SortingTaskStatus.Completed => "已完成",
                SortingTaskStatus.Failed => "失败",
                _ => s.Status.ToString()
            };
        }

        private string GetRobotStatusText(WarehouseGridSimulation.Core.Engine.RobotSnapshot r)
        {
            // 获取机器人紧凑状态描述。
            if (r == null) return "-";
            if (r.IsManualOverrideActive) return "人工控制";
            if (r.IsManualExitAwaitingConfirmation) return "退出归正";
            if (r.IsAwaitingAuthorization) return "等待避让";
            if (_uiController?.CurrentMode == SimulationMode.Sorting)
            {
                var task = _uiController.SortingTaskManager?.GetSnapshots()
                    .FirstOrDefault(s => s.AssignedRobotId == r.Id &&
                                         s.Status != SortingTaskStatus.Completed &&
                                         s.Status != SortingTaskStatus.Failed);
                if (task != null)
                {
                    if (task.Status == SortingTaskStatus.Loading) return "装货中";
                    if (task.Status == SortingTaskStatus.Unloading) return "卸货中";
                    if (task.Status == SortingTaskStatus.MovingToPick) return "前往上货";
                    if (task.Status == SortingTaskStatus.MovingToDrop) return "前往卸货";
                }
            }
            if (r.HasPath && !r.IsPathCompleted ||
                r.MotionState == RobotMotionState.TurningLeft ||
                r.MotionState == RobotMotionState.TurningRight)
            {
                return "作业中";
            }
            if (r.IsWaitingForTask) return "等待任务";
            return "空闲";
        }

        private string GetRobotTargetText(WarehouseGridSimulation.Core.Engine.RobotSnapshot r, int index, System.Collections.Generic.IReadOnlyList<Point> multiTargets)
        {
            // 获取机器人目标栅格坐标描述。
            // r: 机器人实体状态快照；index: 机器人在机群中的索引；multiTargets: 多机/分拣目标坐标集合。
            if (_uiController?.CurrentMode == SimulationMode.Sorting)
            {
                var task = _uiController.SortingTaskManager?.GetSnapshots()
                    .FirstOrDefault(s => s.AssignedRobotId == r.Id &&
                                         s.Status != SortingTaskStatus.Completed &&
                                         s.Status != SortingTaskStatus.Failed);

                if (task != null)
                {
                    if (r.HasCargo || task.Status == SortingTaskStatus.MovingToDrop || task.Status == SortingTaskStatus.Unloading)
                    {
                        return $"{task.DropStationName ?? "卸货"}({task.DropPosition.X},{task.DropPosition.Y})";
                    }
                    return $"{task.PickStationName ?? "上货"}({task.PickPosition.X},{task.PickPosition.Y})";
                }

                if (r.IsWaitingForTask)
                {
                    return $"等待位({r.GridPosition.X},{r.GridPosition.Y})";
                }

                if (r.SortingStage == SortingTaskStatus.MovingToWait)
                {
                    var dest = (r.CurrentPath != null && r.CurrentPath.Count > 0)
                        ? r.CurrentPath[^1]
                        : r.PendingReturnTarget;
                    if (dest.HasValue)
                    {
                        return $"返航({dest.Value.X},{dest.Value.Y})";
                    }
                    return "返航中";
                }
            }

            if (index >= 0 && index < multiTargets.Count)
            {
                return $"({multiTargets[index].X},{multiTargets[index].Y})";
            }
            if (r.TargetGrid.HasValue)
            {
                return $"({r.TargetGrid.Value.X},{r.TargetGrid.Value.Y})";
            }
            return "-";
        }

        private void UpdateMultiAlgoParamsVisibility()
        {
            // 动态显隐多机调度算法专属参数微调面板并紧凑自适应排版。
            if (_cmbMultiAlgorithm == null || _pnlMultiMode == null) return;

            string selectedId = (_cmbMultiAlgorithm.SelectedItem as IMultiAgentPathPlanner)?.Id ?? string.Empty;
            bool isEcbs = string.Equals(selectedId, "ECBS", StringComparison.OrdinalIgnoreCase);
            bool isWhca = string.Equals(selectedId, "WHCAStar", StringComparison.OrdinalIgnoreCase);

            if (_pnlEcbsParams != null) _pnlEcbsParams.Visible = isEcbs;
            if (_pnlWhcaParams != null) _pnlWhcaParams.Visible = isWhca;

            int currentY = _cmbMultiAlgorithm.Bottom + 8;
            if (isEcbs && _pnlEcbsParams != null)
            {
                _pnlEcbsParams.Top = currentY;
                currentY = _pnlEcbsParams.Bottom + 8;
            }
            else if (isWhca && _pnlWhcaParams != null)
            {
                _pnlWhcaParams.Top = currentY;
                currentY = _pnlWhcaParams.Bottom + 8;
            }

            if (_btnStartMultiNav != null)
            {
                _btnStartMultiNav.Top = currentY;
                _btnStartMultiNav.Location = new Point(8, currentY);
                _btnStartMultiNav.Size = new Size(304, 28);
                currentY = _btnStartMultiNav.Bottom + 6;
            }
            if (_btnStopMultiNav != null)
            {
                _btnStopMultiNav.Top = currentY;
                _btnStopMultiNav.Location = new Point(8, currentY);
                _btnStopMultiNav.Size = new Size(304, 28);
                currentY = _btnStopMultiNav.Bottom + 8;
            }
            if (_btnConfirmManualControl != null && _btnExitManualControl != null)
            {
                _btnConfirmManualControl.Top = currentY;
                _btnConfirmManualControl.Location = new Point(8, currentY);
                _btnConfirmManualControl.Size = new Size(148, 26);

                _btnExitManualControl.Top = currentY;
                _btnExitManualControl.Location = new Point(164, currentY);
                _btnExitManualControl.Size = new Size(148, 26);
                currentY = _btnConfirmManualControl.Bottom + 8;
            }
            if (_lblMultiInfo != null)
            {
                _lblMultiInfo.Top = currentY;
                _lblMultiInfo.Location = new Point(8, currentY);
                _lblMultiInfo.Size = new Size(304, 32);
                currentY = _lblMultiInfo.Bottom + 10;
            }
            _pnlMultiMode.Height = currentY;
            UpdateModeControlsLayout();
        }
    }
}
