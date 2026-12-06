using System;
using System.Collections.Concurrent;
using System.Linq;
using System.Diagnostics;
using System.Threading;

namespace WarehouseGridSimulation.Core.Planning
{
    /// <summary>
    /// RCS 专用路径规划并发调度管道 (RcsPlanningDispatcher)。
    /// 解决无节制使用全局 Task.Run 导致的线程池排队饥饿、CPU 打满与过期路径装载问题。
    /// 特性：
    /// 1. 固定并发 Worker 线程池，与系统全局线程池彻底隔离；
    /// 2. 入队新鲜度时效性控制 (Freshness TTL)，超时任务直接丢弃淘汰，避免计算过期任务；
    /// 3. 支持平滑停机与取消管理。
    /// </summary>
    public enum PlanningWorkPriority
    {
        Low,
        Normal,
        High,
        Critical
    }

    public sealed class RcsPlanningDispatcher : IDisposable
    {
        private static readonly Lazy<RcsPlanningDispatcher> _defaultInstance = new Lazy<RcsPlanningDispatcher>(() => new RcsPlanningDispatcher());
        public static RcsPlanningDispatcher Default => _defaultInstance.Value;

        private readonly BlockingCollection<PlanningWorkItem>[] _queues;
        private readonly Thread[] _workerThreads;
        private readonly CancellationTokenSource _cts;
        private bool _isDisposed;

        public int WorkerCount => _workerThreads.Length;
        public int PendingQueueCount => _queues.Sum(queue => queue.Count);

        public RcsPlanningDispatcher(int? maxDegreeOfParallelism = null)
        {
            // 初始化专用路径规划调度管道并启动后台独立计算工作线程。
            // maxDegreeOfParallelism: 最大并发计算线程数，默认根据 CPU 核心数自适应。
            int workers = maxDegreeOfParallelism ?? Math.Clamp(Environment.ProcessorCount / 2, 2, 4);
            _queues = Enum.GetValues<PlanningWorkPriority>()
                .Select(_ => new BlockingCollection<PlanningWorkItem>(new ConcurrentQueue<PlanningWorkItem>()))
                .ToArray();
            _cts = new CancellationTokenSource();
            _workerThreads = new Thread[workers];

            for (int i = 0; i < workers; i++)
            {
                int workerId = i + 1;
                _workerThreads[i] = new Thread(() => WorkerLoop(_cts.Token))
                {
                    Name = $"RcsPlanner_Worker_{workerId}",
                    IsBackground = true,
                    Priority = ThreadPriority.Normal
                };
                _workerThreads[i].Start();
            }
        }

        public bool EnqueuePlanningTask(
            Action work,
            Action onExpired = null,
            double maxQueueWaitMilliseconds = 250.0,
            PlanningWorkPriority priority = PlanningWorkPriority.Normal)
        {
            // 将规划任务排入专用管道并附加入队时效性约束。
            // work: 待执行的路径规划计算逻辑; onExpired: 排队超时未得到计算时的丢弃回调; maxQueueWaitMilliseconds: 最大排队新鲜度容忍毫秒数。
            if (_isDisposed || _cts.IsCancellationRequested || work == null)
            {
                onExpired?.Invoke();
                return false;
            }

            var item = new PlanningWorkItem(work, onExpired, maxQueueWaitMilliseconds);
            try
            {
                return _queues[(int)priority].TryAdd(item);
            }
            catch (InvalidOperationException)
            {
                onExpired?.Invoke();
                return false;
            }
        }

        private void WorkerLoop(CancellationToken ct)
        {
            // 后台规划计算工作线程的主消费循环。
            // ct: 线程取消通知令牌。
            while (!ct.IsCancellationRequested)
            {
                PlanningWorkItem item = null;
                try
                {
                    if (!TryTakeNext(out item, ct))
                    {
                        continue;
                    }

                    if (item.IsExpired)
                    {
                        item.OnExpired?.Invoke();
                        continue;
                    }

                    item.Work?.Invoke();
                }
                catch (OperationCanceledException)
                {
                    break;
                }
                catch
                {
                    // Treat a worker exception as a failed request so callers can release pending state.
                    item?.OnExpired?.Invoke();
                }
            }
        }

        private bool TryTakeNext(out PlanningWorkItem item, CancellationToken ct)
        {
            // Dequeues the highest-priority waiting work item before checking lower-priority queues.
            // item: Receives the selected work item; ct: Cancellation token for worker shutdown.
            for (int priority = (int)PlanningWorkPriority.Critical; priority >= (int)PlanningWorkPriority.Low; priority--)
            {
                if (_queues[priority].TryTake(out item, 0, ct)) return true;
            }
            return _queues[(int)PlanningWorkPriority.Normal].TryTake(out item, 100, ct);
        }

        public void Dispose()
        {
            // 释放规划调度器持有的线程与队列资源。
            if (_isDisposed) return;
            _isDisposed = true;

            try
            {
                _cts.Cancel();
                foreach (var queue in _queues) queue.CompleteAdding();
                foreach (var thread in _workerThreads)
                {
                    if (thread != null && thread.IsAlive)
                    {
                        thread.Join(100);
                    }
                }
            }
            catch
            {
                // 忽略优雅停止期间的并发异常
            }
            finally
            {
                _cts.Dispose();
                foreach (var queue in _queues) queue.Dispose();
            }
        }

        private sealed class PlanningWorkItem
        {
            public Action Work { get; }
            public Action OnExpired { get; }
            public double MaxQueueWaitMilliseconds { get; }
            private readonly long _enqueueTimestamp;

            public bool IsExpired
            {
                get
                {
                    double elapsedMs = (Stopwatch.GetTimestamp() - _enqueueTimestamp) * 1000.0 / Stopwatch.Frequency;
                    return elapsedMs > MaxQueueWaitMilliseconds;
                }
            }

            public PlanningWorkItem(Action work, Action onExpired, double maxQueueWaitMilliseconds)
            {
                // 初始化排队规划工作单元并捕获入队高精度物理时间戳。
                // work: 规划计算委托; onExpired: 超时回调; maxQueueWaitMilliseconds: 最大排队毫秒。
                Work = work;
                OnExpired = onExpired;
                MaxQueueWaitMilliseconds = maxQueueWaitMilliseconds > 0 ? maxQueueWaitMilliseconds : 250.0;
                _enqueueTimestamp = Stopwatch.GetTimestamp();
            }
        }
    }
}
