using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.Extensions.Hosting;
using Microsoft.Extensions.Logging;
using WarehouseGridSimulation.Wes.Models;
using WarehouseGridSimulation.Wes.Services.Grpc;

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
        private readonly IGrpcRobotMonitorClient _grpcMonitorClient;
        private readonly ILogger<ContinuousDispatchService> _logger;

        private readonly object _stateLock = new object();
        private bool _isRunning = false;
        private int _dispatchedCount = 0;
        private double _intervalSeconds = 3.0;
        private string _lastTaskId = null;
        private string _lastError = null;
        private int _pickRoundRobinIndex = 0;

        public bool IsRunning { get { lock (_stateLock) return _isRunning; } }
        public int DispatchedCount { get { lock (_stateLock) return _dispatchedCount; } }
        public double IntervalSeconds { get { lock (_stateLock) return _intervalSeconds; } }

        public ContinuousDispatchService(
            IServiceProvider serviceProvider,
            IRcsTaskClient rcsClient,
            ILogger<ContinuousDispatchService> logger,
            IGrpcRobotMonitorClient grpcMonitorClient = null)
        {
            // 初始化持续派发后台服务。
            // serviceProvider: 依赖注入容器提供程序; rcsClient: RCS 任务通信客户端; logger: 日志记录器; grpcMonitorClient: 可选的 gRPC 机器人监控客户端。
            _serviceProvider = serviceProvider;
            _rcsClient = rcsClient ?? throw new ArgumentNullException(nameof(rcsClient));
            _logger = logger;
            _grpcMonitorClient = grpcMonitorClient;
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

                            var pick = await SelectPickStationAsync(stations, pickCandidates, random, stoppingToken).ConfigureAwait(false);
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

        public async Task<RcsStationDto> SelectPickStationAsync(
            IReadOnlyList<RcsStationDto> allStations,
            IReadOnlyList<RcsStationDto> pickCandidates,
            Random random,
            CancellationToken cancellationToken)
        {
            // 在持续派发模式下根据上货口与等待区块拓扑关系选择目标上货站点。
            // allStations: 当前地图全部站点; pickCandidates: 可选上货站点列表; random: 随机数生成器; cancellationToken: 取消令牌。
            if (pickCandidates == null || pickCandidates.Count == 0) return null;
            if (pickCandidates.Count == 1) return pickCandidates[0];

            try
            {
                var waitingStations = allStations?
                    .Where(s => string.Equals(s.Type, "Waiting", StringComparison.OrdinalIgnoreCase))
                    .ToList();

                if (waitingStations != null && waitingStations.Count > 0 && _grpcMonitorClient != null)
                {
                    // 1. 将等待区站点按 4-邻接聚类切分为独立等待区块并与空间邻接/最近的上货口绑定
                    var clusters = ClusterWaitingStations(waitingStations);
                    var clustersByPickId = new Dictionary<int, List<List<RcsStationDto>>>();
                    var waitingGridsByPickId = new Dictionary<int, HashSet<(int X, int Y)>>();
                    foreach (var pick in pickCandidates)
                    {
                        clustersByPickId[pick.Id] = new List<List<RcsStationDto>>();
                        waitingGridsByPickId[pick.Id] = new HashSet<(int X, int Y)>();
                    }

                    foreach (var cluster in clusters)
                    {
                        var adjacentPicks = pickCandidates
                            .Where(p => cluster.Any(g => Math.Abs(g.X - p.X) + Math.Abs(g.Y - p.Y) == 1))
                            .OrderBy(p => p.Id)
                            .ToList();

                        var boundPick = adjacentPicks.Count > 0
                            ? adjacentPicks.First()
                            : pickCandidates
                                .OrderBy(p => cluster.Min(g => Math.Abs(g.X - p.X) + Math.Abs(g.Y - p.Y)))
                                .ThenBy(p => p.Id)
                                .First();

                        if (clustersByPickId.TryGetValue(boundPick.Id, out var pickClusterList))
                        {
                            pickClusterList.Add(cluster);
                        }

                        if (waitingGridsByPickId.TryGetValue(boundPick.Id, out var gridSet))
                        {
                            foreach (var pt in cluster)
                            {
                                gridSet.Add((pt.X, pt.Y));
                            }
                        }
                    }

                    // 拓扑判据：统计是否存在连接多个等待区块 (>= 2) 的上货口
                    bool hasMultiBlockPick = clustersByPickId.Values.Any(list => list.Count >= 2);

                    // 若各个上货口均只邻接单一等待区块 (如 WarehouseMap1 独立双通道)，不使用排队车数垄断策略，直接持续均匀派发
                    if (!hasMultiBlockPick)
                    {
                        int nextIdx = (Interlocked.Increment(ref _pickRoundRobinIndex) & 0x7FFFFFFF) % pickCandidates.Count;
                        return pickCandidates[nextIdx];
                    }

                    // 2. 仅当存在单上货口连接多个等待区块时，调用 gRPC 客户端拉取当前机群实时状态并按停靠车数泄洪
                    var robotListResponse = await _grpcMonitorClient.GetRobotStatusListAsync(cancellationToken).ConfigureAwait(false);
                    if (robotListResponse?.Success == true && robotListResponse.Robots != null)
                    {
                        // 3. 统计各个上货口绑定的等待区内停稳待命的小车数量 (线速度 <= 0.05 且空载)
                        var readyRobotsByPickId = new Dictionary<int, int>();
                        foreach (var pick in pickCandidates)
                        {
                            readyRobotsByPickId[pick.Id] = 0;
                        }

                        foreach (var robot in robotListResponse.Robots)
                        {
                            bool isReadyAndStopped = robot.LinearSpeed <= 0.05f && !robot.HasCargo;
                            if (!isReadyAndStopped) continue;

                            var robotGrid = (robot.GridX, robot.GridY);
                            foreach (var kvp in waitingGridsByPickId)
                            {
                                if (kvp.Value.Contains(robotGrid))
                                {
                                    readyRobotsByPickId[kvp.Key]++;
                                    break;
                                }
                            }
                        }

                        int maxCount = readyRobotsByPickId.Values.DefaultIfEmpty(0).Max();
                        var bestPicks = pickCandidates.Where(p => readyRobotsByPickId.TryGetValue(p.Id, out int cnt) && cnt == maxCount).ToList();

                        if (bestPicks.Count > 0)
                        {
                            var chosen = bestPicks[random.Next(bestPicks.Count)];
                            _logger?.LogDebug("[WES持续派发选站] 单上货口多区块小车停靠统计: {Distribution}，选中: {Chosen} (停靠数: {Count})",
                                string.Join(", ", readyRobotsByPickId.Select(kv => $"{kv.Key}:{kv.Value}台")),
                                chosen.Name,
                                maxCount);
                            return chosen;
                        }
                    }
                }
            }
            catch (Exception ex)
            {
                _logger?.LogDebug(ex, "[WES持续派发选站] 智能选站计算异常，降级为轮询选择");
            }

            int fallbackIdx = (Interlocked.Increment(ref _pickRoundRobinIndex) & 0x7FFFFFFF) % pickCandidates.Count;
            return pickCandidates[fallbackIdx];
        }

        private static List<List<RcsStationDto>> ClusterWaitingStations(List<RcsStationDto> waitingStations)
        {
            // 将等待区站点按空间 4-邻接连通性聚类为独立等待区块。
            // waitingStations: 待聚类的等待区站点集合。
            var clusters = new List<List<RcsStationDto>>();
            var unvisited = new HashSet<(int X, int Y)>(waitingStations.Select(s => (s.X, s.Y)));
            var stationsByGrid = waitingStations.GroupBy(s => (s.X, s.Y)).ToDictionary(g => g.Key, g => g.First());
            var neighborDirs = new[] { (1, 0), (-1, 0), (0, 1), (0, -1) };

            while (unvisited.Count > 0)
            {
                var seed = unvisited.First();
                unvisited.Remove(seed);

                var cluster = new List<RcsStationDto>();
                if (stationsByGrid.TryGetValue(seed, out var seedStation))
                {
                    cluster.Add(seedStation);
                }

                var queue = new Queue<(int X, int Y)>();
                queue.Enqueue(seed);

                while (queue.Count > 0)
                {
                    var cur = queue.Dequeue();
                    foreach (var d in neighborDirs)
                    {
                        var neighbor = (cur.X + d.Item1, cur.Y + d.Item2);
                        if (unvisited.Contains(neighbor))
                        {
                            unvisited.Remove(neighbor);
                            if (stationsByGrid.TryGetValue(neighbor, out var st))
                            {
                                cluster.Add(st);
                            }
                            queue.Enqueue(neighbor);
                        }
                    }
                }

                clusters.Add(cluster);
            }

            return clusters;
        }
    }
}
