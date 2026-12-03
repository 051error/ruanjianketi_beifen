using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Forms;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;

namespace WarehouseGridSimulation.MapEditor
{
    /// <summary>
    /// 基于 GDI+ 高性能双缓冲渲染的交互式地图绘制网格画布控件。
    /// </summary>
    public class MapCanvasControl : Control
    {
        private EditorModel _model;
        private float _zoom = 1.0f;
        private PointF _panOffset = new PointF(30f, 30f);
        private Point _lastMouseLocation;
        private bool _isPanning;
        private bool _isPainting;
        private bool _lastRightClick;
        private GridPoint? _hoverGrid;
        private GridPoint? _lastPaintedGrid;

        private const float BaseCellPixels = 28f;

        public event Action<GridPoint?> HoverGridChanged;

        [System.ComponentModel.DesignerSerializationVisibility(System.ComponentModel.DesignerSerializationVisibility.Hidden)]
        public float Zoom
        {
            get => _zoom;
            set
            {
                _zoom = Math.Clamp(value, 0.2f, 5.0f);
                Invalidate();
            }
        }

        public MapCanvasControl()
        {
            // 初始化画布并开启双缓冲抗锯齿绘制。
            SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.ResizeRedraw, true);
            UpdateStyles();
            BackColor = Color.FromArgb(245, 247, 250);
            DoubleBuffered = true;
        }

        public void BindModel(EditorModel model)
        {
            // 绑定地图编辑器模型并订阅重绘通知。
            // model: 待绑定的编辑器数据模型。
            if (_model != null)
            {
                _model.MapChanged -= OnModelMapChanged;
            }
            _model = model;
            if (_model != null)
            {
                _model.MapChanged += OnModelMapChanged;
            }
            ResetView();
        }

        public void ResetView()
        {
            // 重置视口缩放与平移偏移量并居中显示地图。
            if (_model?.CurrentMap == null) return;
            int w = _model.CurrentMap.Width;
            int h = _model.CurrentMap.Height;

            float mapPixelW = w * BaseCellPixels;
            float mapPixelH = h * BaseCellPixels;

            float fitZoomX = (Width - 60f) / Math.Max(1f, mapPixelW);
            float fitZoomY = (Height - 60f) / Math.Max(1f, mapPixelH);
            _zoom = Math.Clamp(Math.Min(fitZoomX, fitZoomY), 0.3f, 2.0f);

            float totalW = mapPixelW * _zoom;
            float totalH = mapPixelH * _zoom;
            _panOffset = new PointF(Math.Max(20f, (Width - totalW) / 2f), Math.Max(20f, (Height - totalH) / 2f));
            Invalidate();
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            // 渲染整个地图画布，包括底图网格、障碍物、站点、机器人与悬停指示。
            // e: 绘图事件参数。
            base.OnPaint(e);

            var g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.InterpolationMode = InterpolationMode.HighQualityBicubic;

            if (_model?.CurrentMap == null) return;
            var map = _model.CurrentMap;

            float cellSize = BaseCellPixels * _zoom;
            float startX = _panOffset.X;
            float startY = _panOffset.Y;
            float mapWidthPx = map.Width * cellSize;
            float mapHeightPx = map.Height * cellSize;

            // 1. 绘制地图外部阴影与背景
            using (var shadowBrush = new SolidBrush(Color.FromArgb(20, 0, 0, 0)))
            {
                g.FillRectangle(shadowBrush, startX + 4, startY + 4, mapWidthPx, mapHeightPx);
            }
            using (var bgBrush = new SolidBrush(Color.White))
            {
                g.FillRectangle(bgBrush, startX, startY, mapWidthPx, mapHeightPx);
            }

            // 2. 绘制栅格线
            using (var gridPen = new Pen(Color.FromArgb(230, 235, 240), 1f))
            {
                for (int x = 0; x <= map.Width; x++)
                {
                    float px = startX + x * cellSize;
                    g.DrawLine(gridPen, px, startY, px, startY + mapHeightPx);
                }
                for (int y = 0; y <= map.Height; y++)
                {
                    float py = startY + y * cellSize;
                    g.DrawLine(gridPen, startX, py, startX + mapWidthPx, py);
                }
            }

            // 3. 绘制障碍物
            using (var obsBrush = new SolidBrush(Color.FromArgb(70, 75, 85)))
            {
                foreach (var obs in map.Obstacles)
                {
                    float cellX = startX + obs.X * cellSize;
                    float cellY = startY + obs.Y * cellSize;
                    g.FillRectangle(obsBrush, cellX + 1, cellY + 1, cellSize - 1, cellSize - 1);
                }
            }

            // 4. 绘制站点
            using (var pickBrush = new SolidBrush(Color.FromArgb(46, 204, 113)))
            using (var dropBrush = new SolidBrush(Color.FromArgb(230, 126, 34)))
            using (var waitBrush = new SolidBrush(Color.FromArgb(52, 152, 219)))
            using (var textBrush = new SolidBrush(Color.White))
            using (var font = new Font("Microsoft YaHei UI", Math.Max(7f, cellSize * 0.28f), FontStyle.Bold))
            using (var sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center })
            {
                foreach (var st in map.Stations)
                {
                    float cellX = startX + st.X * cellSize;
                    float cellY = startY + st.Y * cellSize;
                    var brush = string.Equals(st.Type, "Pick", StringComparison.OrdinalIgnoreCase) ? pickBrush
                              : (string.Equals(st.Type, "Drop", StringComparison.OrdinalIgnoreCase) ? dropBrush : waitBrush);

                    g.FillRectangle(brush, cellX + 1, cellY + 1, cellSize - 1, cellSize - 1);

                    if (cellSize >= 16f)
                    {
                        string label = string.Equals(st.Type, "Pick", StringComparison.OrdinalIgnoreCase) ? "上"
                                     : (string.Equals(st.Type, "Drop", StringComparison.OrdinalIgnoreCase) ? "卸" : "待");
                        g.DrawString($"{label}{st.Id}", font, textBrush, new RectangleF(cellX, cellY, cellSize, cellSize), sf);
                    }
                }
            }

            // 5. 绘制初始机器人
            using (var robotBrush = new SolidBrush(Color.FromArgb(241, 196, 15)))
            using (var robotPen = new Pen(Color.FromArgb(214, 137, 16), 2f))
            using (var arrowPen = new Pen(Color.FromArgb(44, 62, 80), 2f) { CustomEndCap = new AdjustableArrowCap(3, 4) })
            using (var robotFont = new Font("Arial", Math.Max(6f, cellSize * 0.25f), FontStyle.Bold))
            using (var robotTextBrush = new SolidBrush(Color.FromArgb(44, 62, 80)))
            using (var sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center })
            {
                foreach (var r in map.InitialRobots)
                {
                    float cellX = startX + r.X * cellSize;
                    float cellY = startY + r.Y * cellSize;
                    float radius = cellSize * 0.38f;
                    float cx = cellX + cellSize / 2f;
                    float cy = cellY + cellSize / 2f;

                    g.FillEllipse(robotBrush, cx - radius, cy - radius, radius * 2, radius * 2);
                    g.DrawEllipse(robotPen, cx - radius, cy - radius, radius * 2, radius * 2);

                    // 绘制方向箭头
                    PointF end = GetOrientationPoint(cx, cy, radius * 0.8f, r.Orientation);
                    g.DrawLine(arrowPen, cx, cy, end.X, end.Y);

                    if (cellSize >= 20f)
                    {
                        g.DrawString($"R{r.Id}", robotFont, robotTextBrush, new RectangleF(cellX, cellY + cellSize * 0.5f, cellSize, cellSize * 0.5f), sf);
                    }
                }
            }

            // 6. 悬停提示外框
            if (_hoverGrid.HasValue)
            {
                var hg = _hoverGrid.Value;
                if (hg.X >= 0 && hg.X < map.Width && hg.Y >= 0 && hg.Y < map.Height)
                {
                    float hx = startX + hg.X * cellSize;
                    float hy = startY + hg.Y * cellSize;
                    using (var hoverPen = new Pen(Color.FromArgb(52, 152, 219), 2f))
                    {
                        g.DrawRectangle(hoverPen, hx, hy, cellSize, cellSize);
                    }
                }
            }

            // 7. 外边框
            using (var borderPen = new Pen(Color.FromArgb(149, 165, 166), 2f))
            {
                g.DrawRectangle(borderPen, startX, startY, mapWidthPx, mapHeightPx);
            }
        }

        protected override void OnMouseDown(MouseEventArgs e)
        {
            // 处理鼠标按下事件（中键拖动画布，左键右键执行网格绘制或擦除）。
            // e: 鼠标操作事件参数。
            base.OnMouseDown(e);
            _lastMouseLocation = e.Location;

            if (e.Button == MouseButtons.Middle || (ModifierKeys & Keys.Space) == Keys.Space)
            {
                _isPanning = true;
                Cursor = Cursors.SizeAll;
                return;
            }

            if (e.Button == MouseButtons.Left || e.Button == MouseButtons.Right)
            {
                _isPainting = true;
                _lastRightClick = e.Button == MouseButtons.Right;
                var pt = ScreenToGrid(e.Location);
                if (pt.HasValue)
                {
                    _lastPaintedGrid = pt.Value;
                    _model?.ApplyBrush(pt.Value.X, pt.Value.Y, _lastRightClick);
                }
            }
        }

        protected override void OnMouseMove(MouseEventArgs e)
        {
            // 处理鼠标移动事件（平移视口、连续拖动涂抹以及高亮悬浮网格）。
            // e: 鼠标移动事件参数。
            base.OnMouseMove(e);

            if (_isPanning)
            {
                float dx = e.Location.X - _lastMouseLocation.X;
                float dy = e.Location.Y - _lastMouseLocation.Y;
                _panOffset = new PointF(_panOffset.X + dx, _panOffset.Y + dy);
                _lastMouseLocation = e.Location;
                Invalidate();
                return;
            }

            var grid = ScreenToGrid(e.Location);
            if (!Equals(grid, _hoverGrid))
            {
                _hoverGrid = grid;
                HoverGridChanged?.Invoke(_hoverGrid);
                Invalidate();
            }

            if (_isPainting && grid.HasValue)
            {
                if (!Equals(grid, _lastPaintedGrid))
                {
                    _lastPaintedGrid = grid.Value;
                    _model?.ApplyBrush(grid.Value.X, grid.Value.Y, _lastRightClick);
                }
            }

            _lastMouseLocation = e.Location;
        }

        protected override void OnMouseUp(MouseEventArgs e)
        {
            // 处理鼠标松开事件并复位交互状态标记。
            // e: 鼠标松开事件参数。
            base.OnMouseUp(e);
            _isPanning = false;
            _isPainting = false;
            _lastPaintedGrid = null;
            Cursor = Cursors.Default;
        }

        protected override void OnMouseWheel(MouseEventArgs e)
        {
            // 处理鼠标滚轮缩放并以当前鼠标位置为中心对齐视口。
            // e: 鼠标滚轮事件参数。
            base.OnMouseWheel(e);

            float oldZoom = _zoom;
            float factor = e.Delta > 0 ? 1.15f : 0.85f;
            float newZoom = Math.Clamp(_zoom * factor, 0.2f, 5.0f);
            if (Math.Abs(newZoom - oldZoom) < 0.001f) return;

            // 以鼠标点为缩放锚点调整平移偏移量
            float mouseX = e.Location.X;
            float mouseY = e.Location.Y;
            float mapRelX = (mouseX - _panOffset.X) / oldZoom;
            float mapRelY = (mouseY - _panOffset.Y) / oldZoom;

            _zoom = newZoom;
            _panOffset = new PointF(mouseX - mapRelX * _zoom, mouseY - mapRelY * _zoom);
            Invalidate();
        }

        private GridPoint? ScreenToGrid(Point screenPoint)
        {
            // 将屏幕像素点坐标换算为地图的网格坐标索引。
            // screenPoint: 屏幕像素坐标点。
            if (_model?.CurrentMap == null) return null;
            var map = _model.CurrentMap;

            float cellSize = BaseCellPixels * _zoom;
            float relX = screenPoint.X - _panOffset.X;
            float relY = screenPoint.Y - _panOffset.Y;

            int gx = (int)Math.Floor(relX / cellSize);
            int gy = (int)Math.Floor(relY / cellSize);

            if (gx < 0 || gx >= map.Width || gy < 0 || gy >= map.Height) return null;
            return new GridPoint(gx, gy);
        }

        private static PointF GetOrientationPoint(float cx, float cy, float len, string orientation)
        {
            // 计算指定朝向末端箭头的像素点坐标。
            // cx: 中心点 X; cy: 中心点 Y; len: 箭头长度; orientation: 方向名称。
            if (string.Equals(orientation, "Right", StringComparison.OrdinalIgnoreCase)) return new PointF(cx + len, cy);
            if (string.Equals(orientation, "Down", StringComparison.OrdinalIgnoreCase)) return new PointF(cx, cy + len);
            if (string.Equals(orientation, "Left", StringComparison.OrdinalIgnoreCase)) return new PointF(cx - len, cy);
            return new PointF(cx, cy - len); // 默认 Up
        }

        private void OnModelMapChanged()
        {
            // 模型地图数据变更时的重绘回调。
            Invalidate();
        }
    }
}
