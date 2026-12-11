using System.Threading;
using System.Threading.Tasks;
using WarehouseGridSimulation.Wes.Models;

namespace WarehouseGridSimulation.Wes.Services
{
    public class RcsTaskDispatchRequest
    {
        public string TaskId { get; set; }
        public string TaskType { get; set; } = "Move";
        public string Source { get; set; }
        public string Destination { get; set; }
    }

    public class RcsTaskDispatchResult
    {
        public bool Success { get; set; }
        public WesTaskStatus? Status { get; set; }
        public string Message { get; set; }
        public bool IsConflict { get; set; }
        public bool IsNetworkError { get; set; }

        public static RcsTaskDispatchResult Accepted(string message = "任务已接收") =>
            new RcsTaskDispatchResult { Success = true, Status = WesTaskStatus.Pending, Message = message };

        public static RcsTaskDispatchResult Conflict(string message) =>
            new RcsTaskDispatchResult { Success = false, IsConflict = true, Message = message };

        public static RcsTaskDispatchResult Failure(string message, bool isNetworkError = false) =>
            new RcsTaskDispatchResult { Success = false, Message = message, IsNetworkError = isNetworkError };
    }

    public class RcsTaskQueryResult
    {
        public bool Success { get; set; }
        public string TaskId { get; set; }
        public WesTaskStatus? Status { get; set; }
        public string InternalStatus { get; set; }
        public bool HasArrivedAtPick { get; set; }
        public string ErrorMessage { get; set; }
        public bool IsNotFound { get; set; }
        public bool IsNetworkError { get; set; }

        public static RcsTaskQueryResult Found(string taskId, WesTaskStatus status, string errorMessage = null, string internalStatus = null, bool hasArrivedAtPick = false) =>
            new RcsTaskQueryResult { Success = true, TaskId = taskId, Status = status, ErrorMessage = errorMessage, InternalStatus = internalStatus, HasArrivedAtPick = hasArrivedAtPick };

        public static RcsTaskQueryResult NotFound(string taskId) =>
            new RcsTaskQueryResult { Success = false, TaskId = taskId, IsNotFound = true, ErrorMessage = "RCS 中未找到该任务" };

        public static RcsTaskQueryResult NetworkError(string taskId, string message) =>
            new RcsTaskQueryResult { Success = false, TaskId = taskId, IsNetworkError = true, ErrorMessage = message };
    }

    /// <summary>
    /// RCS 地图站点数据传输对象。
    /// </summary>
    public class RcsStationDto
    {
        public int Id { get; set; }
        public string Name { get; set; }
        public string Type { get; set; }
        public int X { get; set; }
        public int Y { get; set; }
    }

    /// <summary>
    /// WES 访问 RCS 调度系统的客户端抽象接口。
    /// 第一版默认提供 Mock 实现以便在脱机单体模式下验证，第二版切换为真实 HTTP 客户端。
    /// </summary>
    public interface IRcsTaskClient
    {
        Task<RcsTaskDispatchResult> DispatchTaskAsync(RcsTaskDispatchRequest request, CancellationToken cancellationToken = default);
        Task<RcsTaskQueryResult> QueryTaskStatusAsync(string taskId, CancellationToken cancellationToken = default);
        Task<System.Collections.Generic.IReadOnlyList<RcsStationDto>> GetStationsAsync(CancellationToken cancellationToken = default);
        Task<Grpc.WesRobotListResponseDto> GetRobotStatusListAsync(CancellationToken cancellationToken = default);
    }
}
