using System;
using System.Net;
using System.Net.Http;
using System.Net.Http.Json;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using WarehouseGridSimulation.Wes.Models;

namespace WarehouseGridSimulation.Wes.Services
{
    public class RcsApiTaskDto
    {
        public string TaskId { get; set; }
        public string TaskType { get; set; }
        public string Source { get; set; }
        public string Destination { get; set; }
        public string Status { get; set; }
        public string InternalStatus { get; set; }
        public string FailureReason { get; set; }
        public int? AssignedRobotId { get; set; }
    }

    /// <summary>
    /// 基于 HTTP 调用的真实 RCS 客户端实现。
    /// 接口契约：
    /// POST /api/v1/tasks
    /// GET  /api/v1/tasks/{taskId}
    /// </summary>
    public class HttpRcsTaskClient : IRcsTaskClient
    {
        private static readonly JsonSerializerOptions JsonOptions = new JsonSerializerOptions
        {
            PropertyNameCaseInsensitive = true
        };

        private readonly HttpClient _httpClient;

        public HttpRcsTaskClient(HttpClient httpClient)
        {
            _httpClient = httpClient ?? throw new ArgumentNullException(nameof(httpClient));
        }

        public async Task<RcsTaskDispatchResult> DispatchTaskAsync(RcsTaskDispatchRequest request, CancellationToken cancellationToken = default)
        {
            if (request == null) return RcsTaskDispatchResult.Failure("请求为空");

            try
            {
                var payload = new
                {
                    taskId = request.TaskId,
                    taskType = request.TaskType,
                    source = request.Source,
                    destination = request.Destination
                };

                using var response = await _httpClient.PostAsJsonAsync("api/v1/tasks", payload, JsonOptions, cancellationToken).ConfigureAwait(false);

                if (response.IsSuccessStatusCode)
                {
                    return RcsTaskDispatchResult.Accepted();
                }

                string content = await response.Content.ReadAsStringAsync(cancellationToken).ConfigureAwait(false);

                if (response.StatusCode == HttpStatusCode.Conflict)
                {
                    return RcsTaskDispatchResult.Conflict(ExtractErrorMessage(content, "RCS 报告任务冲突"));
                }

                if (response.StatusCode == HttpStatusCode.BadRequest)
                {
                    return RcsTaskDispatchResult.Failure(ExtractErrorMessage(content, "RCS 参数校验未通过"), isNetworkError: false);
                }

                return RcsTaskDispatchResult.Failure($"RCS 返回错误 [{(int)response.StatusCode}]: {content}", isNetworkError: false);
            }
            catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
            {
                throw;
            }
            catch (Exception ex)
            {
                // 超时或连接异常属于网络故障，不得直接判定 RCS 未收到
                return RcsTaskDispatchResult.Failure($"HTTP 请求失败: {ex.Message}", isNetworkError: true);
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
                using var response = await _httpClient.GetAsync($"api/v1/tasks/{Uri.EscapeDataString(taskId)}", cancellationToken).ConfigureAwait(false);

                if (response.StatusCode == HttpStatusCode.NotFound)
                {
                    return RcsTaskQueryResult.NotFound(taskId);
                }

                if (!response.IsSuccessStatusCode)
                {
                    string errContent = await response.Content.ReadAsStringAsync(cancellationToken).ConfigureAwait(false);
                    return RcsTaskQueryResult.NetworkError(taskId, $"RCS 响应非正常状态码 {(int)response.StatusCode}: {errContent}");
                }

                var dto = await response.Content.ReadFromJsonAsync<RcsApiTaskDto>(JsonOptions, cancellationToken).ConfigureAwait(false);
                if (dto == null)
                {
                    return RcsTaskQueryResult.NetworkError(taskId, "RCS 返回空响应数据");
                }

                var status = ParseRcsStatus(dto.Status);
                string internalStatus = dto.InternalStatus ?? string.Empty;
                bool hasArrivedAtPick = false;
                string lowerInternal = internalStatus.ToLowerInvariant();
                if (lowerInternal is "loading" or "movingtodrop" or "unloading" or "completed" || status == WesTaskStatus.Completed)
                {
                    hasArrivedAtPick = true;
                }
                return RcsTaskQueryResult.Found(dto.TaskId, status, dto.FailureReason, dto.InternalStatus, hasArrivedAtPick);
            }
            catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
            {
                throw;
            }
            catch (Exception ex)
            {
                return RcsTaskQueryResult.NetworkError(taskId, $"查询任务异常: {ex.Message}");
            }
        }

        public async Task<System.Collections.Generic.IReadOnlyList<RcsStationDto>> GetStationsAsync(CancellationToken cancellationToken = default)
        {
            try
            {
                using var response = await _httpClient.GetAsync("api/v1/stations", cancellationToken).ConfigureAwait(false);
                if (response.IsSuccessStatusCode)
                {
                    var stations = await response.Content.ReadFromJsonAsync<System.Collections.Generic.List<RcsStationDto>>(JsonOptions, cancellationToken).ConfigureAwait(false);
                    return stations ?? (System.Collections.Generic.IReadOnlyList<RcsStationDto>)Array.Empty<RcsStationDto>();
                }
            }
            catch { }
            return Array.Empty<RcsStationDto>();
        }

        public async Task<Grpc.WesRobotListResponseDto> GetRobotStatusListAsync(CancellationToken cancellationToken = default)
        {
            try
            {
                using var response = await _httpClient.GetAsync("api/v1/robots", cancellationToken).ConfigureAwait(false);
                if (response.IsSuccessStatusCode)
                {
                    var result = await response.Content.ReadFromJsonAsync<Grpc.WesRobotListResponseDto>(JsonOptions, cancellationToken).ConfigureAwait(false);
                    if (result != null) return result;
                }

                string errContent = await response.Content.ReadAsStringAsync(cancellationToken).ConfigureAwait(false);
                return new Grpc.WesRobotListResponseDto
                {
                    Success = false,
                    ErrorMessage = $"RCS 响应非正常状态码 {(int)response.StatusCode}: {errContent}",
                    Robots = Array.Empty<Grpc.WesRobotMonitoringDto>()
                };
            }
            catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
            {
                throw;
            }
            catch (Exception ex)
            {
                return new Grpc.WesRobotListResponseDto
                {
                    Success = false,
                    ErrorMessage = $"HTTP 监控请求失败: {ex.Message}",
                    Robots = Array.Empty<Grpc.WesRobotMonitoringDto>()
                };
            }
        }

        private static WesTaskStatus ParseRcsStatus(string statusText)
        {
            if (string.IsNullOrWhiteSpace(statusText)) return WesTaskStatus.Pending;

            if (Enum.TryParse<WesTaskStatus>(statusText, true, out var parsed))
            {
                return parsed;
            }

            // 兼容 RCS 内部更细维度的状态枚举
            return statusText.ToLowerInvariant() switch
            {
                "movingtopick" or "waitingpick" or "movingtodrop" or "waitingdrop" or "loading" or "unloading" => WesTaskStatus.Running,
                "completed" => WesTaskStatus.Completed,
                "failed" => WesTaskStatus.Failed,
                _ => WesTaskStatus.Pending
            };
        }

        private static string ExtractErrorMessage(string content, string defaultMessage)
        {
            if (string.IsNullOrWhiteSpace(content)) return defaultMessage;
            try
            {
                using var doc = JsonDocument.Parse(content);
                if (doc.RootElement.TryGetProperty("error", out var err) || doc.RootElement.TryGetProperty("message", out err))
                {
                    return err.GetString() ?? defaultMessage;
                }
            }
            catch { }
            return content;
        }
    }
}
