using System;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.Extensions.Configuration;
using Microsoft.Extensions.Hosting;
using Microsoft.Extensions.Logging;
using WarehouseGridSimulation.Wes.Models;

namespace WarehouseGridSimulation.Wes.Services
{
    /// <summary>
    /// WES 任务状态后台定时轮询托管服务。
    /// 定期同步处于未终结状态（Pending / Running）的任务执行进度。
    /// 遇到网络波动时保持当前已知状态，绝不误将网络问题标记为任务失败。
    /// </summary>
    public class TaskStatusPollingService : BackgroundService
    {
        private readonly IWesTaskRepository _repository;
        private readonly IRcsTaskClient _rcsClient;
        private readonly ILogger<TaskStatusPollingService> _logger;
        private readonly TimeSpan _pollingInterval;

        public TaskStatusPollingService(
            IWesTaskRepository repository,
            IRcsTaskClient rcsClient,
            IConfiguration configuration,
            ILogger<TaskStatusPollingService> logger)
        {
            _repository = repository ?? throw new ArgumentNullException(nameof(repository));
            _rcsClient = rcsClient ?? throw new ArgumentNullException(nameof(rcsClient));
            _logger = logger;

            double intervalSeconds = configuration?.GetValue<double>("Wes:PollingIntervalSeconds", 1.0) ?? 1.0;
            if (intervalSeconds <= 0.1) intervalSeconds = 1.0;
            _pollingInterval = TimeSpan.FromSeconds(intervalSeconds);
        }

        protected override async Task ExecuteAsync(CancellationToken stoppingToken)
        {
            _logger?.LogInformation("WES 任务状态轮询服务已启动，轮询间隔: {Interval}s", _pollingInterval.TotalSeconds);

            while (!stoppingToken.IsCancellationRequested)
            {
                try
                {
                    await PollActiveTasksAsync(stoppingToken).ConfigureAwait(false);
                }
                catch (OperationCanceledException) when (stoppingToken.IsCancellationRequested)
                {
                    break;
                }
                catch (Exception ex)
                {
                    _logger?.LogWarning(ex, "轮询活跃任务时发生非致命异常");
                }

                try
                {
                    await Task.Delay(_pollingInterval, stoppingToken).ConfigureAwait(false);
                }
                catch (OperationCanceledException)
                {
                    break;
                }
            }

            _logger?.LogInformation("WES 任务状态轮询服务已平稳停止");
        }

        public async Task PollActiveTasksAsync(CancellationToken cancellationToken)
        {
            var activeTasks = _repository.GetAll()
                .Where(t => t.Status == WesTaskStatus.Pending || t.Status == WesTaskStatus.Running)
                .ToList();

            if (activeTasks.Count == 0) return;

            foreach (var task in activeTasks)
            {
                if (cancellationToken.IsCancellationRequested) break;

                try
                {
                    var queryResult = await _rcsClient.QueryTaskStatusAsync(task.TaskId, cancellationToken).ConfigureAwait(false);

                    if (queryResult.Success && queryResult.Status.HasValue)
                    {
                        var newStatus = queryResult.Status.Value;
                        bool updated = false;

                        if (queryResult.HasArrivedAtPick && !task.ArrivedAtPickAt.HasValue)
                        {
                            task.ArrivedAtPickAt = DateTime.UtcNow;
                            updated = true;
                        }

                        if (task.Status != newStatus)
                        {
                            task.Status = newStatus;
                            if (newStatus == WesTaskStatus.Failed)
                            {
                                task.ErrorMessage = queryResult.ErrorMessage ?? "RCS 报告任务执行失败";
                            }
                            else if (newStatus == WesTaskStatus.Completed)
                            {
                                task.ErrorMessage = null;
                                if (!task.ArrivedAtPickAt.HasValue)
                                {
                                    task.ArrivedAtPickAt = DateTime.UtcNow;
                                }
                            }
                            updated = true;
                            _logger?.LogInformation("任务 #{TaskId} 状态已更新为 {Status}", task.TaskId, newStatus);
                        }

                        if (updated)
                        {
                            task.UpdatedAt = DateTime.UtcNow;
                            _repository.Update(task);
                        }
                    }
                    else if (queryResult.IsNetworkError)
                    {
                        // 网络异常保留原状态，不标记失败
                        _logger?.LogDebug("任务 #{TaskId} 查询状态网络异常，保留原状态: {Message}", task.TaskId, queryResult.ErrorMessage);
                    }
                    else if (queryResult.IsNotFound)
                    {
                        _logger?.LogDebug("任务 #{TaskId} 在 RCS 中未找到", task.TaskId);
                    }
                }
                catch (Exception ex)
                {
                    _logger?.LogWarning(ex, "查询任务 #{TaskId} 状态异常", task.TaskId);
                }
            }
        }
    }
}
