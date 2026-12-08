using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Wes.Models;

namespace WarehouseGridSimulation.Wes.Services
{
    /// <summary>
    /// 基于并发字典的内存任务仓储实现。
    /// 【注意】内存保存方式仅用于开发与仿真，应用程序或进程重启后已保存的任务数据将丢失。
    /// </summary>
    public class InMemoryWesTaskRepository : IWesTaskRepository
    {
        private readonly ConcurrentDictionary<string, WesTask> _tasks = new ConcurrentDictionary<string, WesTask>(StringComparer.OrdinalIgnoreCase);

        public WesTask GetById(string taskId)
        {
            if (string.IsNullOrWhiteSpace(taskId)) return null;
            return _tasks.TryGetValue(taskId, out var task) ? task : null;
        }

        public IReadOnlyList<WesTask> GetAll()
        {
            return _tasks.Values.OrderByDescending(t => t.CreatedAt).ToList();
        }

        public bool TryAdd(WesTask task)
        {
            if (task == null || string.IsNullOrWhiteSpace(task.TaskId)) return false;
            task.UpdatedAt = DateTime.UtcNow;
            return _tasks.TryAdd(task.TaskId, task);
        }

        public void Update(WesTask task)
        {
            if (task == null || string.IsNullOrWhiteSpace(task.TaskId)) return;
            task.UpdatedAt = DateTime.UtcNow;
            _tasks.AddOrUpdate(task.TaskId, task, (k, old) => task);
        }

        public void Clear()
        {
            _tasks.Clear();
        }

        public int ClearCompleted()
        {
            var completedKeys = _tasks.Values
                .Where(t => t.Status == WesTaskStatus.Completed || t.Status == WesTaskStatus.Failed)
                .Select(t => t.TaskId)
                .ToList();

            int removed = 0;
            foreach (var key in completedKeys)
            {
                if (_tasks.TryRemove(key, out _))
                {
                    removed++;
                }
            }
            return removed;
        }
    }
}
