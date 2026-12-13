using System;
using System.Diagnostics;
using System.Drawing;
using System.Linq;
using System.Windows.Forms;
using SkiaSharp;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Skia.Controls;
using WarehouseGridSimulation.Skia.Rendering;
using WarehouseGridSimulation.Skia.UI;

namespace WarehouseGridSimulation.Skia.Forms
{
    /// <summary>
    /// 承载窗口生命周期并将交互状态委托给仿真界面协调器。
    /// </summary>
    public sealed partial class MainForm : Form
    {
        private bool _firstLayout = true;
        private readonly SimulationApp _app;
        private readonly SimulationUiController _uiController;
        private readonly SkiaWarehouseRenderer _renderer;
        private readonly ViewportController _viewport;
        private readonly Timer _renderTimer;
        private readonly Stopwatch _stopwatch;
        private readonly WarehouseGridSimulation.Skia.Http.RcsHttpServer _httpServer;
        private readonly WarehouseGridSimulation.Skia.Http.RcsTcpServer _tcpServer;
        private readonly WarehouseGridSimulation.Skia.Http.RcsUdpServer _udpServer;
        private readonly WarehouseGridSimulation.Skia.Http.RcsGrpcServer _grpcServer;

        private SkiaCanvasControl _skiaCanvas;
        private double _lastPaintSeconds = -1.0;
        private double _averageFrameSeconds;
        private double _lastSortingTaskListRefreshSeconds;
        private double _lastRobotStatusRefreshSeconds;
        private float _renderFps;

        public MainForm()
        {
            // 组合窗口、交互协调器和渲染基础设施。
            _app = new SimulationApp();
            _renderer = new SkiaWarehouseRenderer();
            _viewport = new ViewportController();

            Text = "仓储多机器人 RCS 调度仿真系统 (SkiaSharp 矢量渲染)";
            Size = new Size(1260, 840);
            StartPosition = FormStartPosition.CenterScreen;
            MinimumSize = new Size(960, 640);
            DoubleBuffered = true;
            BackColor = Color.FromArgb(240, 244, 248);
            KeyPreview = true;

            InitializeControls();
            var viewAdapter = new WinFormsSimulationViewAdapter(this, _lblTargetInfo, _btnStartNavigation, _cmbAlgorithm, _lblMultiInfo);
            _uiController = new SimulationUiController(_app, viewAdapter, viewAdapter, viewAdapter);
            if (_cmbMultiAlgorithm != null)
            {
                _cmbMultiAlgorithm.DisplayMember = "Name";
                _cmbMultiAlgorithm.ValueMember = "Id";
                _cmbMultiAlgorithm.DataSource = WarehouseGridSimulation.Core.Planning.MultiAgentPlannerRegistry.GetAll().ToList();
            }
            if (_cmbSortingAlgorithm != null)
            {
                _cmbSortingAlgorithm.DisplayMember = "Name";
                _cmbSortingAlgorithm.ValueMember = "Id";
                _cmbSortingAlgorithm.DataSource = WarehouseGridSimulation.Core.Planning.MultiAgentPlannerRegistry.GetAll().ToList();
            }
            _app.SetBackgroundWorkerEnabled(true);

            _stopwatch = Stopwatch.StartNew();
            _renderTimer = new Timer { Interval = 16 };
            _renderTimer.Tick += OnRenderTimerTick;

            // 初始化内嵌轻量通信服务 (HTTP:5000, TCP:5001, UDP:5002, gRPC:5003)，监听来自 WES 的多协议调度
            _httpServer = new WarehouseGridSimulation.Skia.Http.RcsHttpServer(_app, 5000);
            _tcpServer = new WarehouseGridSimulation.Skia.Http.RcsTcpServer(_app, 5001);
            _udpServer = new WarehouseGridSimulation.Skia.Http.RcsUdpServer(_app, 5002);
            _grpcServer = new WarehouseGridSimulation.Skia.Http.RcsGrpcServer(_app, 5003);

            // 监听任务池更新事件，外部下发任务时立即唤醒看板刷新
            _app.TaskPoolUpdated += () =>
            {
                if (IsHandleCreated && !IsDisposed)
                {
                    try { BeginInvoke((Action)(() => UpdateSortingTaskList(true))); } catch { }
                }
            };
        }

        protected override void OnShown(EventArgs e)
        {
            // 窗体显示后居中地图并启动刷新计时器、物理仿真与 HTTP/TCP/UDP/gRPC 监听
            base.OnShown(e);
            CenterGridInView();
            _skiaCanvas?.Focus();
            _renderTimer.Start();
            _app.Start();
            _ = _httpServer?.StartAsync();
            _ = _tcpServer?.StartAsync();
            _ = _udpServer?.StartAsync();
            _ = _grpcServer?.StartAsync();
        }

        protected override void OnFormClosing(FormClosingEventArgs e)
        {
            // 用户点击 X 瞬间停止渲染计时器并隐藏窗体，实现 0ms 秒关视觉体验
            _renderTimer?.Stop();
            Hide();
            base.OnFormClosing(e);
        }

        protected override void OnFormClosed(FormClosedEventArgs e)
        {
            base.OnFormClosed(e);
            // 确保应用程序进程连同后台网络服务与线程彻底干净退出，绝不残留无界面僵尸进程
            Environment.Exit(0);
        }

        protected override void Dispose(bool disposing)
        {
            // 释放窗口、渲染器、网络服务和仿真资源。
            if (disposing)
            {
                _renderTimer?.Stop();
                _renderTimer?.Dispose();

                // 异步后台快速释放网络服务，绝不阻塞 UI 主线程消息循环
                var grpc = _grpcServer;
                var udp = _udpServer;
                var tcp = _tcpServer;
                var http = _httpServer;
                System.Threading.Tasks.Task.Run(() =>
                {
                    try { grpc?.Dispose(); } catch { }
                    try { udp?.Dispose(); } catch { }
                    try { tcp?.Dispose(); } catch { }
                    try { http?.Dispose(); } catch { }
                });

                _uiController?.Dispose();
                _renderer?.Dispose();
                _app?.Dispose();
            }
            base.Dispose(disposing);
        }

        protected override void OnResize(EventArgs e)
        {
            // 窗口尺寸改变后重建工具栏并完成首次地图居中。
            base.OnResize(e);
            if (_app == null) return;
            if (_firstLayout && ClientSize.Width > 100 && ClientSize.Height > 100)
            {
                CenterGridInView();
                _firstLayout = false;
            }
            if (_uiController?.CurrentMode == SimulationMode.Sorting)
            {
                UpdateSortingModeLayout();
            }
        }

        private void CenterGridInView()
        {
            // 将当前地图居中显示在可用绘图视口。
            if (_app.CurrentMap == null) return;
            _viewport.CenterGridInView(ClientSize.Width, ClientSize.Height, _app.CurrentMap.Width, _app.CurrentMap.Height);
        }

        private void OnRenderTimerTick(object sender, EventArgs e)
        {
            // 推进界面交互状态并请求下一帧窗口重绘。
            _uiController.MaintainFrameState();
            if (_lblSimulationSpeedStatus != null)
            {
                string reason = _uiController.SpeedLimitReason;
                _lblSimulationSpeedStatus.Text = string.IsNullOrEmpty(reason)
                    ? $"实际倍率: {_uiController.EffectiveSpeedMultiplier:0}×"
                    : $"实际倍率: {_uiController.EffectiveSpeedMultiplier:0}×（{reason}）";
            }
            if (_lblSortingSimulationSpeedStatus != null)
            {
                string reason = _uiController.SpeedLimitReason;
                _lblSortingSimulationSpeedStatus.Text = string.IsNullOrEmpty(reason)
                    ? $"实际: {_uiController.EffectiveSpeedMultiplier:0}×"
                    : $"实际: {_uiController.EffectiveSpeedMultiplier:0}×（{reason}）";
            }
            UpdateManualControlButtons();
            UpdateSortingManualControlButtons();
            double uiRefreshInterval = _uiController.EffectiveSpeedMultiplier >= 5f ? 0.5 : 0.25;
            double now = _stopwatch.Elapsed.TotalSeconds;
            if (now - _lastRobotStatusRefreshSeconds >= uiRefreshInterval)
            {
                _lastRobotStatusRefreshSeconds = now;
                UpdateRobotStatusList();
            }
            if (now - _lastSortingTaskListRefreshSeconds >= uiRefreshInterval)
            {
                _lastSortingTaskListRefreshSeconds = now;
                UpdateSortingTaskList();
            }
            _skiaCanvas?.Invalidate();
        }

        private void OnPaintSkiaSurface(SKCanvas canvas, int width, int height)
        {
            // 将最新仿真快照渲染到 Skia 绘图表面。
            var snapshot = _app.CurrentSnapshot;
            double paintSeconds = _stopwatch.Elapsed.TotalSeconds;
            if (_lastPaintSeconds >= 0 && paintSeconds > _lastPaintSeconds)
            {
                double frameSeconds = paintSeconds - _lastPaintSeconds;
                _averageFrameSeconds = _averageFrameSeconds == 0
                    ? frameSeconds
                    : _averageFrameSeconds * 0.9 + frameSeconds * 0.1;
                _renderFps = (float)(1.0 / _averageFrameSeconds);
            }
            _lastPaintSeconds = paintSeconds;

            float interpolationAlpha = CalculateInterpolationAlpha(snapshot);
            _renderer.Render(
                canvas,
                width,
                height,
                _app.CurrentMap,
                snapshot,
                _viewport.OffsetX,
                _viewport.OffsetY,
                _viewport.Scale,
                ViewportController.BaseCellPixels,
                _uiController.CurrentMode,
                _uiController.SelectedTarget,
                _chkShowPathChecked,
                _chkShowTargetLinesChecked,
                _uiController.MultiTargets,
                _viewport.IsViewportHudMinimized,
                _viewport.IsStatusHudMinimized,
                ref _viewport.ViewportHudRect,
                ref _viewport.StatusHudRect,
                ref _viewport.ViewportMinBtnRect,
                ref _viewport.StatusMinBtnRect,
                _renderFps,
                interpolationAlpha,
                _uiController.SelectedRobotId,
                _uiController.MultiNavigationElapsedSeconds,
                _uiController.CompletedTaskCount,
                _uiController.TaskEfficiencyPerMinute);
        }

        private float CalculateInterpolationAlpha(WarehouseGridSimulation.Core.Engine.SimulationSnapshot snapshot)
        {
            // 计算两个固定仿真快照之间的位姿插值比例。
            // snapshot: 最近一次发布的仿真状态。
            if (snapshot == null || !snapshot.IsRunning || snapshot.IsPaused) return 1f;

            double currentWallClock = (double)Stopwatch.GetTimestamp() / Stopwatch.Frequency;
            double timeSinceSnapshot = Math.Max(0.0, currentWallClock - snapshot.WallClockTimeSeconds);
            float fixedDt = _app.Status.FixedDeltaTime;
            float effectiveMultiplier = Math.Max(1f, _app.Status.EffectiveSpeedMultiplier);
            return fixedDt > 0f ? (float)Math.Clamp(timeSinceSnapshot / (fixedDt / effectiveMultiplier), 0.0, 1.0) : 1f;
        }
    }
}
