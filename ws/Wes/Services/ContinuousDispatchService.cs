using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.Extensions.Hosting;
using Microsoft.Extensions.Logging;
using WarehouseGridSimulation.Wes.Models;

namespace WarehouseGridSimulation.Wes.Services
{
    public class ContinuousDispatchStatusDto
    {
        public bool IsRunning { get; set; }
        public int DispatchedCount { get; set; }
        public double IntervalSeconds { get; set; }
        public string LastTaskId { get; set; }
        public string LastError { get; set; }
    }

    public interface IContinuousDispatchService
    {
        bool IsRunning { get; }
        int DispatchedCount { get; }
        double IntervalSeconds { get; }
        ContinuousDispatchStatusDto GetStatus();
        bool Start(double intervalSeconds = 3.0);
        void Stop();
    }

    /// <summary>
    /// WES 持续任务派发后台服务。
    /// 与 RCS 调度解耦：由 WES 控制派发节奏与数量，WES 下发多少任务，RCS 就只分配执行多少个。
    /// </summary>
    public class ContinuousDispatchService : BackgroundService, IContinuousDispatchService
    {
        private static int _autoTaskSequence = 0;
        private readonly IServiceProvider _serviceProvider;
        private readonly IRcsTaskClient _rcsClient;
        private readonly ILogger<ContinuousDispatchService> _logger;

        private readonly object _stateLock = new object();
        private bool _isRunning = false;
        private int _dispatchedCount = 0;
        private double _intervalSeconds = 3.0;
        private string _lastTaskId = null;
        private string _lastError = null;

        public bool IsRunning { get { lock (_stateLock) return _isRunning; } }
        public int DispatchedCount { get { lock (_stateLock) return _dispatchedCount; } }
        public double IntervalSeconds { get { lock (_stateLock) return _intervalSeconds; } }

        public ContinuousDispatchService(
            IServiceProvider serviceProvider,
            IRcsTaskClient rcsClient,
            ILogger<ContinuousDispatchService> logger)
        {
            _serviceProvider = serviceProvider;
            _rcsClient = rcsClient ?? throw new ArgumentNullException(nameof(rcsClient));
            _logger = logger;
        }

        public ContinuousDispatchStatusDto GetStatus()
        {
            lock (_stateLock)
            {
                return new ContinuousDispatchStatusDto
                {
                    IsRunning = _isRunning,
                    DispatchedCount = _dispatchedCount,
                    IntervalSeconds = _intervalSeconds,
                    LastTaskId = _lastTaskId,
                    LastError = _lastError
                };
            }
        }

        public bool Start(double intervalSeconds = 3.0)
        {
            lock (_stateLock)
            {
                if (_isRunning) return false;
                _intervalSeconds = Math.Max(0.5, intervalSeconds);
                _isRunning = true;
                _lastError = null;
                _logger?.LogInformation("WES 持续派发模式已开启，派发间隔: {Interval}s", _intervalSeconds);
                return true;
            }
        }

        public void Stop()
        {
            lock (_stateLock)
            {
                if (!_isRunning) return;
                _isRunning = false;
                _logger?.LogInformation("WES 持续派发模式已停止，累计派发: {Count} 单", _dispatchedCount);
            }
        }

        protected override async Task ExecuteAsync(CancellationToken stoppingToken)
        {
            var random = new Random();

            while (!stoppingToken.IsCancellationRequested)
            {
                bool active;
                double interval;
                lock (_stateLock)
                {
                    active = _isRunning;
                    interval = _intervalSeconds;
                }

                if (active)
                {
                    try
                    {
                        var stations = await _rcsClient.GetStationsAsync(stoppingToken).ConfigureAwait(false);
                        if (stations != null && stations.Count > 1)
                        {
                            var picks = stations.Where(s => string.Equals(s.Type, "Pick", StringComparison.OrdinalIgnoreCase)).ToList();
                            var drops = stations.Where(s => string.Equals(s.Type, "Drop", StringComparison.OrdinalIgnoreCase)).ToList();

                            var pickCandidates = picks.Count > 0 ? picks : stations.ToList();
                            var dropCandidates = drops.Count > 0 ? drops : stations.ToList();

                            var pick = pickCandidates[random.Next(pickCandidates.Count)];
                            var drop = dropCandidates[random.Next(dropCandidates.Count)];
                            if (pick.Id == drop.Id && dropCandidates.Count > 1)
                            {
                                drop = dropCandidates.FirstOrDefault(d => d.Id != pick.Id) ?? drop;
                            }

                            if (pick.Id != drop.Id)
                            {
                                string taskId = $"AUTO-WES-{DateTime.UtcNow:HHmmssfff}-{Interlocked.Increment(ref _autoTaskSequence):D4}";

                                using var scope = Microsoft.Extensions.DependencyInjection.ServiceProviderServiceExtensions.CreateScope(_serviceProvider);
                                var taskService = (IWesTaskService)scope.ServiceProvider.GetService(typeof(IWesTaskService));

                                var result = await taskService.CreateTaskAsync(new CreateTaskRequest
                                {
                                    TaskId = taskId,
                                    Source = pick.Name,
                                    Destination = drop.Name,
                                    TaskType = "Move"
                                }, stoppingToken).ConfigureAwait(false);

                                lock (_stateLock)
                                {
                                    if (result.Success)
                                    {
                                        _dispatchedCount++;
                                        _lastTaskId = taskId;
                                        _lastError = null;
                                        _logger?.LogInformation("[WES持续派发] 成功派发任务 #{TaskId}: {Pick} -> {Drop}", taskId, pick.Name, drop.Name);
                                    }
                                    else
                                    {
                                        _lastError = result.ErrorMessage;
                                        _logger?.LogWarning("[WES持续派发] 派发失败: {Error}", result.ErrorMessage);
                                    }
                                }
                            }
                        }
                    }
                    catch (OperationCanceledException) when (stoppingToken.IsCancellationRequested)
                    {
                        break;
                    }
                    catch (Exception ex)
                    {
                        lock (_stateLock)
                        {
                            _lastError = ex.Message;
                        }
                        _logger?.LogWarning(ex, "[WES持续派发] 循环发生异常");
                    }
                }

                try
                {
                    int delayMs = (int)(interval * 1000);
                    await Task.Delay(Math.Max(500, delayMs), stoppingToken).ConfigureAwait(false);
                }
                catch (OperationCanceledException)
                {
                    break;
                }
            }
        }
    }
}
