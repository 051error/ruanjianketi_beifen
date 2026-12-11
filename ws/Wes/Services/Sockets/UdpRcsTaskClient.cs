using System;
using System.Collections.Generic;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.Extensions.Configuration;
using WarehouseGridSimulation.Core.Network;
using WarehouseGridSimulation.Wes.Models;

namespace WarehouseGridSimulation.Wes.Services.Sockets
{
    /// <summary>
    /// 基于 UDP (数据报 JSON + ACK 确认应答) 的 RCS 通信客户端。
    /// 内置轻量应用层确认机制与超时防丢包重试，满足低开销套接字任务交互。
    /// </summary>
    public class UdpRcsTaskClient : IRcsTaskClient
    {
        private readonly string _host;
        private readonly int _port;
        private readonly int _timeoutMs;

        public UdpRcsTaskClient(IConfiguration configuration)
        {
            _host = configuration?.GetValue<string>("Rcs:UdpHost") ?? "127.0.0.1";
            _port = configuration?.GetValue<int>("Rcs:UdpPort") ?? 5002;
            int timeoutSeconds = configuration?.GetValue<int>("Rcs:TimeoutSeconds") ?? 5;
            _timeoutMs = Math.Max(1000, timeoutSeconds * 1000);
        }

        public UdpRcsTaskClient(string host, int port, int timeoutSeconds = 5)
        {
            _host = string.IsNullOrWhiteSpace(host) ? "127.0.0.1" : host;
            _port = port > 0 ? port : 5002;
            _timeoutMs = Math.Max(1000, timeoutSeconds * 1000);
        }

        private async Task<SocketMessageEnvelope> SendAndReceiveAsync(SocketMessageEnvelope request, CancellationToken cancellationToken)
        {
            int maxAttempts = 2; // UDP 防丢包：最多重试 1 次 (单次超时 1.5s)
            int singleTimeout = Math.Min(1500, _timeoutMs);

            for (int attempt = 1; attempt <= maxAttempts; attempt++)
            {
                using var cts = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
                cts.CancelAfter(singleTimeout);

                using var udp = new UdpClient();
                // 绑定本地任意可用端口
                udp.Client.Bind(new IPEndPoint(IPAddress.Any, 0));

                byte[] data = Encoding.UTF8.GetBytes(SocketMessageEnvelope.Serialize(request));
                await udp.SendAsync(data, data.Length, _host, _port).ConfigureAwait(false);

                try
                {
                    var result = await udp.ReceiveAsync(cts.Token).ConfigureAwait(false);
                    string respJson = Encoding.UTF8.GetString(result.Buffer);
                    return SocketMessageEnvelope.Deserialize(respJson);
                }
                catch (OperationCanceledException) when (!cancellationToken.IsCancellationRequested)
                {
                    if (attempt == maxAttempts)
                    {
                        throw new TimeoutException($"UDP 请求在重试 {maxAttempts} 次后依然超时未收到 ACK 应答");
                    }
                }
            }

            return null;
        }

        public async Task<RcsTaskDispatchResult> DispatchTaskAsync(RcsTaskDispatchRequest request, CancellationToken cancellationToken = default)
        {
            if (request == null) return RcsTaskDispatchResult.Failure("请求为空");

            try
            {
                var envelope = new SocketMessageEnvelope
                {
                    Action = SocketAction.Dispatch,
                    TaskId = request.TaskId,
                    TaskType = request.TaskType,
                    Source = request.Source,
                    Destination = request.Destination
                };

                var ack = await SendAndReceiveAsync(envelope, cancellationToken).ConfigureAwait(false);
                if (ack == null)
                {
                    return RcsTaskDispatchResult.Failure("UDP 服务端未返回有效信封应答", isNetworkError: true);
                }

                if (ack.Success)
                {
                    return RcsTaskDispatchResult.Accepted(ack.Message ?? "UDP 下发任务已接收 (ACK 确认)");
                }

                if (ack.IsConflict)
                {
                    return RcsTaskDispatchResult.Conflict(ack.ErrorMessage ?? "RCS 报告任务冲突");
                }

                return RcsTaskDispatchResult.Failure(ack.ErrorMessage ?? "RCS 拒绝任务", isNetworkError: false);
            }
            catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
            {
                throw;
            }
            catch (Exception ex)
            {
                return RcsTaskDispatchResult.Failure($"UDP 通信异常: {ex.Message}", isNetworkError: true);
            }
        }

        public async Task<RcsTaskQueryResult> QueryTaskStatusAsync(string taskId, CancellationToken cancellationToken = default)
        {
            if (string.IsNullOrWhiteSpace(taskId))
            {
                return RcsTaskQueryResult.NotFound(taskId);
            }

            try
            {
                var envelope = new SocketMessageEnvelope
                {
                    Action = SocketAction.Query,
                    TaskId = taskId.Trim()
                };

                var ack = await SendAndReceiveAsync(envelope, cancellationToken).ConfigureAwait(false);
                if (ack == null)
                {
                    return RcsTaskQueryResult.NetworkError(taskId, "UDP 查询响应为空");
                }

                if (!ack.Success)
                {
                    if (ack.ErrorMessage != null && ack.ErrorMessage.Contains("不存在"))
                    {
                        return RcsTaskQueryResult.NotFound(taskId);
                    }
                    return RcsTaskQueryResult.NetworkError(taskId, ack.ErrorMessage);
                }

                var status = ParseStatus(ack.Status);
                bool hasArrived = (ack.InternalStatus != null && ack.InternalStatus.ToLowerInvariant() is "loading" or "movingtodrop" or "unloading" or "completed") || status == WesTaskStatus.Completed;
                return RcsTaskQueryResult.Found(ack.TaskId, status, ack.FailureReason, ack.InternalStatus, hasArrived);
            }
            catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
            {
                throw;
            }
            catch (Exception ex)
            {
                return RcsTaskQueryResult.NetworkError(taskId, $"UDP 查询异常: {ex.Message}");
            }
        }

        public async Task<IReadOnlyList<RcsStationDto>> GetStationsAsync(CancellationToken cancellationToken = default)
        {
            try
            {
                var envelope = new SocketMessageEnvelope
                {
                    Action = SocketAction.GetStations
                };

                var ack = await SendAndReceiveAsync(envelope, cancellationToken).ConfigureAwait(false);
                if (ack?.Stations != null)
                {
                    return ack.Stations.Select(s => new RcsStationDto
                    {
                        Id = s.Id,
                        Name = s.Name,
                        Type = s.Type,
                        X = s.X,
                        Y = s.Y
                    }).ToList();
                }
            }
            catch { }
            return Array.Empty<RcsStationDto>();
        }

        public Task<Grpc.WesRobotListResponseDto> GetRobotStatusListAsync(CancellationToken cancellationToken = default)
        {
            return Task.FromResult(new Grpc.WesRobotListResponseDto
            {
                Success = false,
                ErrorMessage = "UDP 客户端请通过 HTTP 统一监控通道读取状态",
                Robots = Array.Empty<Grpc.WesRobotMonitoringDto>()
            });
        }

        private static WesTaskStatus ParseStatus(string statusText)
        {
            if (string.IsNullOrWhiteSpace(statusText)) return WesTaskStatus.Pending;
            if (Enum.TryParse<WesTaskStatus>(statusText, true, out var parsed))
            {
                return parsed;
            }

            return statusText.ToLowerInvariant() switch
            {
                "movingtowait" or "movingtopick" or "loading" or "movingtodrop" or "unloading" => WesTaskStatus.Running,
                "completed" => WesTaskStatus.Completed,
                "failed" => WesTaskStatus.Failed,
                _ => WesTaskStatus.Pending
            };
        }
    }
}
