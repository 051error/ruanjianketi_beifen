using System;
using System.Collections.Concurrent;
using System.Threading;
using System.Threading.Tasks;
using WarehouseGridSimulation.Wes.Models;

namespace WarehouseGridSimulation.Wes.Services
{
    /// <summary>
    /// 脱机测试用 Mock RCS 客户端。
    /// 用于在没有启动真实 RCS 进程时验证 WES 的任务创建、展示和业务逻辑。
    /// </summary>
    public class MockRcsTaskClient : IRcsTaskClient
    {
        private class MockRecord
        {
            public RcsTaskDispatchRequest Request { get; set; }
            public WesTaskStatus Status { get; set; }
            public DateTime AcceptedAt { get; set; }
        }

        private readonly ConcurrentDictionary<string, MockRecord> _records = new ConcurrentDictionary<string, MockRecord>(StringComparer.OrdinalIgnoreCase);

        public Task<RcsTaskDispatchResult> DispatchTaskAsync(RcsTaskDispatchRequest request, CancellationToken cancellationToken = default)
        {
            if (request == null || string.IsNullOrWhiteSpace(request.TaskId))
            {
                return Task.FromResult(RcsTaskDispatchResult.Failure("无效的请求载荷"));
            }

            if (_records.TryGetValue(request.TaskId, out var existing))
            {
                // 幂等性校验：同 ID、同内容视为已接收；同 ID、不同内容视为冲突
                bool sameContent = string.Equals(existing.Request.Source, request.Source, StringComparison.OrdinalIgnoreCase) &&
                                   string.Equals(existing.Request.Destination, request.Destination, StringComparison.OrdinalIgnoreCase);
                if (sameContent)
                {
                    return Task.FromResult(RcsTaskDispatchResult.Accepted("任务已存在（幂等返回）"));
                }
                return Task.FromResult(RcsTaskDispatchResult.Conflict($"任务 ID '{request.TaskId}' 已存在但内容不一致"));
            }

            var record = new MockRecord
            {
                Request = request,
                Status = WesTaskStatus.Pending,
                AcceptedAt = DateTime.UtcNow
            };
            _records[request.TaskId] = record;
            return Task.FromResult(RcsTaskDispatchResult.Accepted());
        }

        public Task<RcsTaskQueryResult> QueryTaskStatusAsync(string taskId, CancellationToken cancellationToken = default)
        {
            if (string.IsNullOrWhiteSpace(taskId) || !_records.TryGetValue(taskId, out var record))
            {
                return Task.FromResult(RcsTaskQueryResult.NotFound(taskId));
            }

            // 脱机自动推进状态，方便阶段一直接观察到状态变动
            var elapsed = DateTime.UtcNow - record.AcceptedAt;
            if (elapsed.TotalSeconds > 10)
            {
                record.Status = WesTaskStatus.Completed;
            }
            else if (elapsed.TotalSeconds > 3)
            {
                record.Status = WesTaskStatus.Running;
            }

            return Task.FromResult(RcsTaskQueryResult.Found(taskId, record.Status));
        }

        public Task<System.Collections.Generic.IReadOnlyList<RcsStationDto>> GetStationsAsync(CancellationToken cancellationToken = default)
        {
            var defaultStations = new System.Collections.Generic.List<RcsStationDto>
            {
                new RcsStationDto { Id = 1, Name = "上货区", Type = "Pick", X = 15, Y = 27 },
                new RcsStationDto { Id = 2, Name = "卸货区-1", Type = "Drop", X = 3, Y = 2 },
                new RcsStationDto { Id = 3, Name = "卸货区-2", Type = "Drop", X = 15, Y = 2 },
                new RcsStationDto { Id = 4, Name = "卸货区-3", Type = "Drop", X = 27, Y = 2 },
                new RcsStationDto { Id = 5, Name = "卸货区-4", Type = "Drop", X = 3, Y = 6 },
                new RcsStationDto { Id = 6, Name = "卸货区-5", Type = "Drop", X = 15, Y = 6 },
                new RcsStationDto { Id = 7, Name = "卸货区-6", Type = "Drop", X = 27, Y = 6 }
            };
            return Task.FromResult<System.Collections.Generic.IReadOnlyList<RcsStationDto>>(defaultStations);
        }

        public Task<Grpc.WesRobotListResponseDto> GetRobotStatusListAsync(CancellationToken cancellationToken = default)
        {
            return Task.FromResult(new Grpc.WesRobotListResponseDto
            {
                Success = true,
                TotalCount = 1,
                ActiveMode = "MockSorting",
                SimulationTime = 10.0f,
                CompletedTasksCount = 0,
                TaskEfficiencyPerMinute = 0.0f,
                AverageRobotWaitSeconds = 0.0f,
                TotalCollisionCount = 0,
                Robots = new[]
                {
                    new Grpc.WesRobotMonitoringDto
                    {
                        Id = 1,
                        StatusText = "空闲待命",
                        GridX = 15,
                        GridY = 25,
                        WorldX = 8.52f,
                        WorldY = 14.02f,
                        Heading = 0.0f,
                        Battery = 100.0f,
                        LinearSpeed = 0.0f,
                        TargetText = "-"
                    }
                }
            });
        }
    }
}
