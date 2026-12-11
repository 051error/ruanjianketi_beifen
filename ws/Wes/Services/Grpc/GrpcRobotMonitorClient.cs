using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using Grpc.Net.Client;
using Microsoft.Extensions.Configuration;
using Microsoft.Extensions.Logging;
using WarehouseGridSimulation.Contracts.Grpc;

namespace WarehouseGridSimulation.Wes.Services.Grpc
{
    public class GrpcRobotMonitorClient : IGrpcRobotMonitorClient, IDisposable
    {
        private readonly string _serverUrl;
        private readonly int _timeoutSeconds;
        private readonly ILogger<GrpcRobotMonitorClient> _logger;
        private GrpcChannel _channel;
        private RobotMonitoring.RobotMonitoringClient _client;
        private readonly object _lock = new object();
        private bool _isDisposed;

        public GrpcRobotMonitorClient(IConfiguration configuration, ILogger<GrpcRobotMonitorClient> logger)
        {
            _serverUrl = configuration?.GetValue<string>("Rcs:GrpcUrl") ?? "http://localhost:5003";
            _timeoutSeconds = configuration?.GetValue<int>("Rcs:TimeoutSeconds", 3) ?? 3;
            _logger = logger;
        }

        public GrpcRobotMonitorClient(string serverUrl, int timeoutSeconds = 3)
        {
            _serverUrl = string.IsNullOrWhiteSpace(serverUrl) ? "http://localhost:5003" : serverUrl;
            _timeoutSeconds = Math.Max(1, timeoutSeconds);
        }

        private RobotMonitoring.RobotMonitoringClient GetOrCreateClient()
        {
            lock (_lock)
            {
                if (_client == null)
                {
                    _channel = GrpcChannel.ForAddress(_serverUrl, new GrpcChannelOptions
                    {
                        HttpHandler = new System.Net.Http.SocketsHttpHandler
                        {
                            EnableMultipleHttp2Connections = true
                        }
                    });
                    _client = new RobotMonitoring.RobotMonitoringClient(_channel);
                }
                return _client;
            }
        }

        public async Task<WesRobotListResponseDto> GetRobotStatusListAsync(CancellationToken cancellationToken = default)
        {
            try
            {
                var client = GetOrCreateClient();
                using var cts = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
                cts.CancelAfter(TimeSpan.FromSeconds(_timeoutSeconds));

                var rpcResponse = await client.GetRobotStatusListAsync(new GetRobotStatusListRequest(), cancellationToken: cts.Token);

                var list = rpcResponse.Robots.Select(r => new WesRobotMonitoringDto
                {
                    Id = r.Id,
                    StatusText = r.StatusText,
                    GridX = r.GridX,
                    GridY = r.GridY,
                    WorldX = r.WorldX,
                    WorldY = r.WorldY,
                    Heading = r.Heading,
                    Battery = r.Battery,
                    HasCargo = r.HasCargo,
                    CurrentTaskId = r.CurrentTaskId,
                    CurrentExternalTaskId = r.CurrentExternalTaskId,
                    TargetText = r.TargetText,
                    LinearSpeed = r.LinearSpeed
                }).ToList();

                return new WesRobotListResponseDto
                {
                    Success = true,
                    TimestampMs = rpcResponse.TimestampMs,
                    TotalCount = rpcResponse.TotalCount,
                    ActiveMode = rpcResponse.ActiveMode,
                    SimulationTime = rpcResponse.SimulationTime,
                    CompletedTasksCount = rpcResponse.CompletedTasksCount,
                    TaskEfficiencyPerMinute = rpcResponse.TaskEfficiencyPerMinute,
                    AverageRobotWaitSeconds = rpcResponse.AverageRobotWaitSeconds,
                    TotalCollisionCount = rpcResponse.TotalCollisionCount,
                    Robots = list
                };
            }
            catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
            {
                throw;
            }
            catch (Exception ex)
            {
                _logger?.LogDebug("gRPC 获取机器人状态异常: {Message}", ex.Message);
                return new WesRobotListResponseDto
                {
                    Success = false,
                    ErrorMessage = $"gRPC 连接异常: {ex.Message}",
                    Robots = Array.Empty<WesRobotMonitoringDto>()
                };
            }
        }

        public void Dispose()
        {
            if (_isDisposed) return;
            _isDisposed = true;
            lock (_lock)
            {
                _channel?.Dispose();
                _channel = null;
                _client = null;
            }
        }
    }
}
