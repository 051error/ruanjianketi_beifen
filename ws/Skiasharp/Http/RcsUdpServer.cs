using System;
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
    /// RCS 专用 UDP 调度服务端。
    /// 基于数据报 JSON + 应用层单播 ACK 机制，监听 5002 端口。
    /// 运行于独立后台异步循环，不阻塞 UI 渲染与物理推进。
    /// </summary>
    public sealed class RcsUdpServer : IDisposable
    {
        private readonly SimulationApp _app;
        private readonly int _port;
        private UdpClient _udpListener;
        private CancellationTokenSource _cts;
        private Task _receiveTask;
        private bool _isDisposed;

        public int Port => _port;
        public bool IsRunning => _udpListener != null;

        public RcsUdpServer(SimulationApp app, int port = 5002)
        {
            _app = app ?? throw new ArgumentNullException(nameof(app));
            _port = port > 0 ? port : 5002;
        }

        public Task StartAsync(CancellationToken cancellationToken = default)
        {
            if (_udpListener != null) return Task.CompletedTask;

            _cts = new CancellationTokenSource();
            _udpListener = new UdpClient(new IPEndPoint(IPAddress.Any, _port));
            _receiveTask = Task.Run(() => ReceiveLoopAsync(_cts.Token));
            _app.Engine?.Log($"[RCS UDP 服务] 已在端口 {_port} 启动监听 (数据报 JSON + ACK 确认)");
            return Task.CompletedTask;
        }

        private async Task ReceiveLoopAsync(CancellationToken token)
        {
            while (!token.IsCancellationRequested)
            {
                try
                {
                    var result = await _udpListener.ReceiveAsync(token).ConfigureAwait(false);
                    string json = Encoding.UTF8.GetString(result.Buffer);

                    var request = SocketMessageEnvelope.Deserialize(json);
                    if (request == null) continue;

                    var response = ProcessRequest(request);
                    string respJson = SocketMessageEnvelope.Serialize(response);
                    byte[] respBytes = Encoding.UTF8.GetBytes(respJson);

                    // 单播回复给客户端的源端点
                    await _udpListener.SendAsync(respBytes, respBytes.Length, result.RemoteEndPoint).ConfigureAwait(false);
                }
                catch (OperationCanceledException)
                {
                    break;
                }
                catch (Exception ex)
                {
                    if (token.IsCancellationRequested) break;
                    _app.Engine?.Log($"[RCS UDP 异常] {ex.Message}");
                    await Task.Delay(50, token).ConfigureAwait(false);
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
                        Message = success ? "任务已通过 UDP 接收并排入分拣队列" : null,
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
                _udpListener?.Close();
                if (_receiveTask != null)
                {
                    await Task.WhenAny(_receiveTask, Task.Delay(500)).ConfigureAwait(false);
                }
            }
            catch { }
            finally
            {
                _udpListener?.Dispose();
                _udpListener = null;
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
