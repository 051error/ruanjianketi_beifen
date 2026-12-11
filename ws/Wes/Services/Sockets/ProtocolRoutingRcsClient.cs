using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using WarehouseGridSimulation.Wes.Models;

namespace WarehouseGridSimulation.Wes.Services.Sockets
{
    public enum RcsProtocolType
    {
        Http = 0,
        Tcp = 1,
        Udp = 2
    }

    public interface IProtocolRoutingRcsClient : IRcsTaskClient
    {
        RcsProtocolType ActiveProtocol { get; set; }
        string ActiveProtocolName { get; }
        int ActivePort { get; }
    }

    /// <summary>
    /// 支持动态协议切换的 RCS 客户端路由门面。
    /// 无论上层是任务下发、状态轮询还是持续派发，全部无缝跟随当前选定的通信协议 (HTTP / TCP / UDP)。
    /// </summary>
    public class ProtocolRoutingRcsClient : IProtocolRoutingRcsClient
    {
        private readonly HttpRcsTaskClient _httpClient;
        private readonly TcpRcsTaskClient _tcpClient;
        private readonly UdpRcsTaskClient _udpClient;

        private RcsProtocolType _activeProtocol = RcsProtocolType.Http;
        private readonly object _lock = new object();

        public RcsProtocolType ActiveProtocol
        {
            get { lock (_lock) return _activeProtocol; }
            set { lock (_lock) _activeProtocol = value; }
        }

        public string ActiveProtocolName => ActiveProtocol switch
        {
            RcsProtocolType.Tcp => "TCP",
            RcsProtocolType.Udp => "UDP",
            _ => "HTTP"
        };

        public int ActivePort => ActiveProtocol switch
        {
            RcsProtocolType.Tcp => 5001,
            RcsProtocolType.Udp => 5002,
            _ => 5000
        };

        public ProtocolRoutingRcsClient(
            HttpRcsTaskClient httpClient,
            TcpRcsTaskClient tcpClient,
            UdpRcsTaskClient udpClient,
            string defaultProtocol = "Http")
        {
            _httpClient = httpClient ?? throw new ArgumentNullException(nameof(httpClient));
            _tcpClient = tcpClient ?? throw new ArgumentNullException(nameof(tcpClient));
            _udpClient = udpClient ?? throw new ArgumentNullException(nameof(udpClient));

            if (Enum.TryParse<RcsProtocolType>(defaultProtocol, true, out var parsed))
            {
                _activeProtocol = parsed;
            }
        }

        private IRcsTaskClient GetCurrentClient()
        {
            return ActiveProtocol switch
            {
                RcsProtocolType.Tcp => _tcpClient,
                RcsProtocolType.Udp => _udpClient,
                _ => _httpClient
            };
        }

        public Task<RcsTaskDispatchResult> DispatchTaskAsync(RcsTaskDispatchRequest request, CancellationToken cancellationToken = default)
        {
            return GetCurrentClient().DispatchTaskAsync(request, cancellationToken);
        }

        public Task<RcsTaskQueryResult> QueryTaskStatusAsync(string taskId, CancellationToken cancellationToken = default)
        {
            return GetCurrentClient().QueryTaskStatusAsync(taskId, cancellationToken);
        }

        public Task<IReadOnlyList<RcsStationDto>> GetStationsAsync(CancellationToken cancellationToken = default)
        {
            return GetCurrentClient().GetStationsAsync(cancellationToken);
        }

        public Task<Grpc.WesRobotListResponseDto> GetRobotStatusListAsync(CancellationToken cancellationToken = default)
        {
            // 机群状态监控统一使用与业务平行的 HTTP 通道 (端口 5000) 提取
            return _httpClient.GetRobotStatusListAsync(cancellationToken);
        }
    }
}
