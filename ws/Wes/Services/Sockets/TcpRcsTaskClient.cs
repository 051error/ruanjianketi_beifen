using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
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
    /// 基于 TCP (换行定界 JSON) 的 RCS 通信客户端。
    /// 满足任务发送与状态查询的工业标准长/短连接套接字通信要求。
    /// </summary>
    public class TcpRcsTaskClient : IRcsTaskClient
    {
        private readonly string _host;
        private readonly int _port;
        private readonly int _timeoutMs;

        public TcpRcsTaskClient(IConfiguration configuration)
        {
            _host = configuration?.GetValue<string>("Rcs:TcpHost") ?? "127.0.0.1";
            _port = configuration?.GetValue<int>("Rcs:TcpPort") ?? 5001;
            int timeoutSeconds = configuration?.GetValue<int>("Rcs:TimeoutSeconds") ?? 5;
            _timeoutMs = Math.Max(1000, timeoutSeconds * 1000);
        }

        public TcpRcsTaskClient(string host, int port, int timeoutSeconds = 5)
        {
            _host = string.IsNullOrWhiteSpace(host) ? "127.0.0.1" : host;
            _port = port > 0 ? port : 5001;
            _timeoutMs = Math.Max(1000, timeoutSeconds * 1000);
        }

        private async Task<SocketMessageEnvelope> SendAndReceiveAsync(SocketMessageEnvelope request, CancellationToken cancellationToken)
        {
            using var cts = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
            cts.CancelAfter(_timeoutMs);

            using var client = new TcpClient();
            await client.ConnectAsync(_host, _port, cts.Token).ConfigureAwait(false);

            using var stream = client.GetStream();
            using var writer = new StreamWriter(stream, new UTF8Encoding(false)) { AutoFlush = true };
            using var reader = new StreamReader(stream, Encoding.UTF8);

            string reqJson = SocketMessageEnvelope.Serialize(request);
            await writer.WriteLineAsync(reqJson).ConfigureAwait(false);

            string respLine = await reader.ReadLineAsync(cts.Token).ConfigureAwait(false);
            if (string.IsNullOrWhiteSpace(respLine))
            {
                throw new IOException("TCP 服务端返回了空应答数据");
            }

            return SocketMessageEnvelope.Deserialize(respLine);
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
                    return RcsTaskDispatchResult.Failure("TCP 服务端未返回有效信封应答", isNetworkError: true);
                }

                if (ack.Success)
                {
                    return RcsTaskDispatchResult.Accepted(ack.Message ?? "TCP 下发任务已接收");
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
                return RcsTaskDispatchResult.Failure($"TCP 通信异常: {ex.Message}", isNetworkError: true);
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
                    return RcsTaskQueryResult.NetworkError(taskId, "TCP 查询响应为空");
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
                return RcsTaskQueryResult.NetworkError(taskId, $"TCP 查询异常: {ex.Message}");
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
                ErrorMessage = "TCP 客户端请通过 HTTP 统一监控通道读取状态",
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
