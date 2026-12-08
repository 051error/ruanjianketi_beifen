using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using WarehouseGridSimulation.Wes.Models;

namespace WarehouseGridSimulation.Wes.Services
{
    public class WesTaskService : IWesTaskService
    {
        private static int _taskCounter = 0;
        private readonly IWesTaskRepository _repository;
        private readonly IRcsTaskClient _rcsClient;

        public WesTaskService(IWesTaskRepository repository, IRcsTaskClient rcsClient)
        {
            _repository = repository ?? throw new ArgumentNullException(nameof(repository));
            _rcsClient = rcsClient ?? throw new ArgumentNullException(nameof(rcsClient));
        }

        public async Task<WesTaskOperationResult> CreateTaskAsync(CreateTaskRequest request, CancellationToken cancellationToken = default)
        {
            if (request == null)
            {
                return WesTaskOperationResult.Fail("请求载荷不能为空");
            }

            if (string.IsNullOrWhiteSpace(request.Source))
            {
                return WesTaskOperationResult.Fail("搬运起点 (Source) 不能为空");
            }

            if (string.IsNullOrWhiteSpace(request.Destination))
            {
                return WesTaskOperationResult.Fail("搬运终点 (Destination) 不能为空");
            }

            string source = request.Source.Trim();
            string destination = request.Destination.Trim();

            if (string.Equals(source, destination, StringComparison.OrdinalIgnoreCase))
            {
                return WesTaskOperationResult.Fail("搬运起点与终点不能相同");
            }

            string taskId = string.IsNullOrWhiteSpace(request.TaskId)
                ? $"TASK-{DateTime.UtcNow:yyyyMMddHHmmss}-{Interlocked.Increment(ref _taskCounter):D4}"
                : request.TaskId.Trim();

            string taskType = string.IsNullOrWhiteSpace(request.TaskType) ? "Move" : request.TaskType.Trim();

            // 1. 本地幂等性检查
            var existingTask = _repository.GetById(taskId);
            if (existingTask != null)
            {
                bool sameContent = string.Equals(existingTask.Source, source, StringComparison.OrdinalIgnoreCase) &&
                                   string.Equals(existingTask.Destination, destination, StringComparison.OrdinalIgnoreCase) &&
                                   string.Equals(existingTask.TaskType, taskType, StringComparison.OrdinalIgnoreCase);

                if (sameContent)
                {
                    return WesTaskOperationResult.Ok(existingTask);
                }

                return WesTaskOperationResult.Conflict($"任务 ID '{taskId}' 已存在但内容不一致 (原任务: {existingTask.Source}->{existingTask.Destination}, 新任务: {source}->{destination})");
            }

            // 2. 本地持久化（内存存储，初始状态为 Pending）
            var newTask = new WesTask(taskId, source, destination, taskType);
            if (!_repository.TryAdd(newTask))
            {
                // 并发重复添加保护
                var current = _repository.GetById(taskId);
                if (current != null && string.Equals(current.Source, source, StringComparison.OrdinalIgnoreCase) &&
                    string.Equals(current.Destination, destination, StringComparison.OrdinalIgnoreCase))
                {
                    return WesTaskOperationResult.Ok(current);
                }
                return WesTaskOperationResult.Conflict($"并发冲突：任务 ID '{taskId}' 已存在");
            }

            // 3. 异步下发给 RCS
            try
            {
                var dispatchResult = await _rcsClient.DispatchTaskAsync(new RcsTaskDispatchRequest
                {
                    TaskId = newTask.TaskId,
                    TaskType = newTask.TaskType,
                    Source = newTask.Source,
                    Destination = newTask.Destination
                }, cancellationToken).ConfigureAwait(false);

                if (dispatchResult.Success)
                {
                    // 接收成功不代表完成，保持 Pending 状态
                    newTask.ErrorMessage = null;
                }
                else if (dispatchResult.IsConflict)
                {
                    newTask.Status = WesTaskStatus.Failed;
                    newTask.ErrorMessage = $"RCS 冲突: {dispatchResult.Message}";
                }
                else if (dispatchResult.IsNetworkError)
                {
                    // 网络超时或连接失败时，不得擅自认定失败或换号重试，记录待确认状态
                    newTask.ErrorMessage = $"下发结果待确认 (网络原因): {dispatchResult.Message}";
                }
                else
                {
                    newTask.Status = WesTaskStatus.Failed;
                    newTask.ErrorMessage = $"RCS 拒绝: {dispatchResult.Message}";
                }
            }
            catch (Exception ex)
            {
                newTask.ErrorMessage = $"下发异常: {ex.Message}";
            }
            finally
            {
                _repository.Update(newTask);
            }

            return WesTaskOperationResult.Ok(newTask);
        }

        public WesTask GetTask(string taskId)
        {
            return _repository.GetById(taskId);
        }

        public IReadOnlyList<WesTask> GetAllTasks()
        {
            return _repository.GetAll();
        }

        public int ClearCompletedTasks()
        {
            return _repository.ClearCompleted();
        }
    }
}
