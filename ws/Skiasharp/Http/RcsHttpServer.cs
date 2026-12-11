using System;
using System.Linq;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.Http;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.Hosting;
using Microsoft.Extensions.Logging;
using WarehouseGridSimulation.Core.App;

namespace WarehouseGridSimulation.Skia.Http
{
    public class RcsCreateTaskRequest
    {
        public string TaskId { get; set; }
        public string TaskType { get; set; } = "Move";
        public string Source { get; set; }
        public string Destination { get; set; }
    }

    /// <summary>
    /// RCS 专用的内嵌轻量 HTTP 服务 (基于 Kestrel)。
    /// 独立运行于后台异步线程中，不直接操作 SkiaSharp 渲染与 WinForms 窗体。
    /// </summary>
    public sealed class RcsHttpServer : IDisposable
    {
        private readonly SimulationApp _app;
        private readonly int _port;
        private IHost _host;
        private bool _isDisposed;

        public int Port => _port;
        public bool IsRunning => _host != null;

        public RcsHttpServer(SimulationApp app, int port = 5000)
        {
            _app = app ?? throw new ArgumentNullException(nameof(app));
            _port = port > 0 ? port : 5000;
        }

        public async Task StartAsync(CancellationToken cancellationToken = default)
        {
            if (_host != null) return;

            var builder = WebApplication.CreateBuilder();

            // 仅输出基础告警日志，保持控制台整洁
            builder.Logging.ClearProviders();
            builder.Logging.AddConsole().SetMinimumLevel(LogLevel.Warning);

            builder.WebHost.UseKestrel(options =>
            {
                options.ListenLocalhost(_port);
            });

            var webApp = builder.Build();

            // 1. 接收任务接口：POST /api/v1/tasks
            webApp.MapPost("/api/v1/tasks", (RcsCreateTaskRequest req) =>
            {
                if (req == null)
                {
                    return Results.BadRequest(new { error = "请求载荷不能为空" });
                }

                if (string.IsNullOrWhiteSpace(req.Source))
                {
                    return Results.BadRequest(new { error = "搬运起点 (source) 不能为空" });
                }

                if (string.IsNullOrWhiteSpace(req.Destination))
                {
                    return Results.BadRequest(new { error = "搬运终点 (destination) 不能为空" });
                }

                string taskId = string.IsNullOrWhiteSpace(req.TaskId) ? Guid.NewGuid().ToString("N") : req.TaskId.Trim();

                var (success, task, errorMessage, isConflict) = _app.HandleExternalCreateTask(
                    req.Source.Trim(),
                    req.Destination.Trim(),
                    taskId);

                if (success)
                {
                    return Results.Ok(new
                    {
                        taskId = task.TaskId,
                        taskType = "Move",
                        source = task.Source,
                        destination = task.Destination,
                        status = task.Status,
                        assignedRobotId = task.AssignedRobotId,
                        message = "任务已接收并排入分拣队列"
                    });
                }

                if (isConflict)
                {
                    return Results.Conflict(new
                    {
                        error = errorMessage,
                        taskId = taskId
                    });
                }

                return Results.BadRequest(new
                {
                    error = errorMessage,
                    taskId = taskId
                });
            });

            // 2. 查询任务接口：GET /api/v1/tasks/{taskId}
            webApp.MapGet("/api/v1/tasks/{taskId}", (string taskId) =>
            {
                if (string.IsNullOrWhiteSpace(taskId))
                {
                    return Results.BadRequest(new { error = "任务 ID 不能为空" });
                }

                var task = _app.GetExternalTaskInfo(taskId.Trim());
                if (task == null)
                {
                    return Results.NotFound(new
                    {
                        error = $"任务 '{taskId}' 不存在",
                        taskId = taskId
                    });
                }

                return Results.Ok(new
                {
                    taskId = task.TaskId,
                    taskType = "Move",
                    source = task.Source,
                    destination = task.Destination,
                    status = task.Status,
                    internalStatus = task.InternalStatus,
                    assignedRobotId = task.AssignedRobotId,
                    failureReason = task.FailureReason
                });
            });

            // 3. 查询当前地图有效站点接口：GET /api/v1/stations
            webApp.MapGet("/api/v1/stations", () =>
            {
                var stations = _app.GetCurrentStations()
                    .Select(s => new
                    {
                        id = s.Id,
                        name = s.Name,
                        type = s.Type.ToString(),
                        x = s.Position.X,
                        y = s.Position.Y
                    })
                    .ToList();
                return Results.Ok(stations);
            });

            // 4. 查询全机群实时状态与系统效能指标接口：GET /api/v1/robots
            webApp.MapGet("/api/v1/robots", () =>
            {
                var response = RcsRobotMonitoringHelper.BuildStatusResponse(_app);
                return Results.Ok(response);
            });

            _host = webApp;
            await _host.StartAsync(cancellationToken).ConfigureAwait(false);
            _app.Engine?.Log($"[RCS HTTP 服务] 已在 http://localhost:{_port} 启动监听");
        }

        public async Task StopAsync(CancellationToken cancellationToken = default)
        {
            if (_host == null) return;
            try
            {
                await _host.StopAsync(cancellationToken).ConfigureAwait(false);
            }
            finally
            {
                _host.Dispose();
                _host = null;
            }
        }

        public void Dispose()
        {
            if (_isDisposed) return;
            _isDisposed = true;
            try
            {
                _host?.StopAsync(TimeSpan.FromSeconds(2)).GetAwaiter().GetResult();
            }
            catch { }
            finally
            {
                _host?.Dispose();
                _host = null;
            }
        }
    }
}
