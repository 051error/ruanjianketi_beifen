using System;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Network;

namespace WarehouseGridSimulation.Skia.Http
{
    /// <summary>
    /// RCS 专用 TCP 调度服务端。
    /// 基于行定界 JSON (Line-delimited JSON, 换行符 \n 结尾) 协议，监听 5001 端口。
    /// 运行于独立后台异步任务，不阻塞 UI 与物理仿真循环。
    /// </summary>
    public sealed class RcsTcpServer : IDisposable
    {
        private readonly SimulationApp _app;
        private readonly int _port;
        private TcpListener _listener;
        private CancellationTokenSource _cts;
        private Task _listenTask;
        private bool _isDisposed;

        public int Port => _port;
        public bool IsRunning => _listener != null;

        public RcsTcpServer(SimulationApp app, int port = 5001)
        {
            _app = app ?? throw new ArgumentNullException(nameof(app));
            _port = port > 0 ? port : 5001;
        }

        public Task StartAsync(CancellationToken cancellationToken = default)
        {
            if (_listener != null) return Task.CompletedTask;

            _cts = new CancellationTokenSource();
            _listener = new TcpListener(IPAddress.Any, _port);
            _listener.Start();
            _listenTask = Task.Run(() => AcceptLoopAsync(_cts.Token));
            _app.Engine?.Log($"[RCS TCP 服务] 已在端口 {_port} 启动监听 (换行定界 JSON 协议)");
            return Task.CompletedTask;
        }

        private async Task AcceptLoopAsync(CancellationToken token)
        {
            while (!token.IsCancellationRequested)
            {
                try
                {
                    var client = await _listener.AcceptTcpClientAsync(token).ConfigureAwait(false);
                    _ = Task.Run(() => HandleClientAsync(client, token), token);
                }
                catch (OperationCanceledException)
                {
                    break;
                }
                catch (Exception ex)
                {
                    if (token.IsCancellationRequested) break;
                    _app.Engine?.Log($"[RCS TCP 接收异常] {ex.Message}");
                    await Task.Delay(100, token).ConfigureAwait(false);
                }
            }
        }

        private async Task HandleClientAsync(TcpClient client, CancellationToken token)
        {
            using (client)
            using (var stream = client.GetStream())
            using (var reader = new StreamReader(stream, Encoding.UTF8))
            using (var writer = new StreamWriter(stream, new UTF8Encoding(false)) { AutoFlush = true })
            {
                while (!token.IsCancellationRequested && client.Connected)
                {
                    string line;
                    try
                    {
                        line = await reader.ReadLineAsync(token).ConfigureAwait(false);
                    }
                    catch
                    {
                        break;
                    }

                    if (line == null) break; // 客户端关闭连接
                    if (string.IsNullOrWhiteSpace(line)) continue;

                    var request = SocketMessageEnvelope.Deserialize(line);
                    if (request == null)
                    {
                        var badResponse = new SocketMessageEnvelope
                        {
                            Action = "error_ack",
                            Success = false,
                            ErrorMessage = "无效的 JSON 格式"
                        };
                        await writer.WriteLineAsync(SocketMessageEnvelope.Serialize(badResponse)).ConfigureAwait(false);
                        continue;
                    }

                    var response = ProcessRequest(request);
                    string respJson = SocketMessageEnvelope.Serialize(response);
                    await writer.WriteLineAsync(respJson).ConfigureAwait(false);
                }
            }
        }

        private SocketMessageEnvelope ProcessRequest(SocketMessageEnvelope req)
        {
            string action = req.Action?.ToLowerInvariant();
            switch (action)
            {
                case SocketAction.Dispatch:
                {
                    string taskId = string.IsNullOrWhiteSpace(req.TaskId) ? Guid.NewGuid().ToString("N") : req.TaskId.Trim();
                    var (success, task, errorMessage, isConflict) = _app.HandleExternalCreateTask(
                        req.Source?.Trim(),
                        req.Destination?.Trim(),
                        taskId);

                    return new SocketMessageEnvelope
                    {
                        Action = SocketAction.DispatchAck,
                        TaskId = taskId,
                        TaskType = "Move",
                        Source = task?.Source,
                        Destination = task?.Destination,
                        Success = success,
                        Status = task?.Status,
                        AssignedRobotId = task?.AssignedRobotId,
                        IsConflict = isConflict,
                        Message = success ? "任务已通过 TCP 接收并排入分拣队列" : null,
                        ErrorMessage = errorMessage
                    };
                }

                case SocketAction.Query:
                {
                    if (string.IsNullOrWhiteSpace(req.TaskId))
                    {
                        return new SocketMessageEnvelope
                        {
                            Action = SocketAction.QueryAck,
                            Success = false,
                            ErrorMessage = "查询任务 ID 不能为空"
                        };
                    }

                    var taskInfo = _app.GetExternalTaskInfo(req.TaskId.Trim());
                    if (taskInfo == null)
                    {
                        return new SocketMessageEnvelope
                        {
                            Action = SocketAction.QueryAck,
                            TaskId = req.TaskId,
                            Success = false,
                            ErrorMessage = $"任务 '{req.TaskId}' 不存在"
                        };
                    }

                    return new SocketMessageEnvelope
                    {
                        Action = SocketAction.QueryAck,
                        TaskId = taskInfo.TaskId,
                        TaskType = "Move",
                        Source = taskInfo.Source,
                        Destination = taskInfo.Destination,
                        Success = true,
                        Status = taskInfo.Status,
                        InternalStatus = taskInfo.InternalStatus,
                        AssignedRobotId = taskInfo.AssignedRobotId,
                        FailureReason = taskInfo.FailureReason
                    };
                }

                case SocketAction.GetStations:
                {
                    var stations = _app.GetCurrentStations()
                        .Select(s => new NetworkStationItem
                        {
                            Id = s.Id,
                            Name = s.Name,
                            Type = s.Type.ToString(),
                            X = s.Position.X,
                            Y = s.Position.Y
                        })
                        .ToList();

                    return new SocketMessageEnvelope
                    {
                        Action = SocketAction.StationsAck,
                        Success = true,
                        Stations = stations
                    };
                }

                default:
                {
                    return new SocketMessageEnvelope
                    {
                        Action = "error_ack",
                        Success = false,
                        ErrorMessage = $"不支持的操作动作: {req.Action}"
                    };
                }
            }
        }

        public async Task StopAsync()
        {
            try
            {
                _cts?.Cancel();
                _listener?.Stop();
                if (_listenTask != null)
                {
                    await Task.WhenAny(_listenTask, Task.Delay(500)).ConfigureAwait(false);
                }
            }
            catch { }
            finally
            {
                _listener = null;
                _cts?.Dispose();
                _cts = null;
            }
        }

        public void Dispose()
        {
            if (_isDisposed) return;
            _isDisposed = true;
            StopAsync().GetAwaiter().GetResult();
        }
    }
}
