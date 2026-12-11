using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;

namespace WarehouseGridSimulation.Wes.Services.Grpc
{
    public class WesRobotMonitoringDto
    {
        public int Id { get; set; }
        public string StatusText { get; set; }
        public int GridX { get; set; }
        public int GridY { get; set; }
        public float WorldX { get; set; }
        public float WorldY { get; set; }
        public float Heading { get; set; }
        public float Battery { get; set; }
        public bool HasCargo { get; set; }
        public int CurrentTaskId { get; set; }
        public string CurrentExternalTaskId { get; set; }
        public string TargetText { get; set; }
        public float LinearSpeed { get; set; }
        public bool IsInWaitingZone { get; set; }
    }

    public class WesRobotListResponseDto
    {
        public bool Success { get; set; }
        public string ErrorMessage { get; set; }
        public int TotalCount { get; set; }
        public int OnlineRobotsCount { get; set; }
        public string ActiveMode { get; set; }
        public long TimestampMs { get; set; }
        public float SimulationTime { get; set; }
        public int CompletedTasksCount { get; set; }
        public float TaskEfficiencyPerMinute { get; set; }
        public float AverageRobotWaitSeconds { get; set; }
        public int TotalCollisionCount { get; set; }
        public IReadOnlyList<WesRobotMonitoringDto> Robots { get; set; }
    }

    /// <summary>
    /// WES 通过 gRPC 远程读取 RCS 机器人状态列表的客户端接口。
    /// </summary>
    public interface IGrpcRobotMonitorClient
    {
        Task<WesRobotListResponseDto> GetRobotStatusListAsync(CancellationToken cancellationToken = default);
    }
}
