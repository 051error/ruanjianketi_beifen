using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using WarehouseGridSimulation.Wes.Models;

namespace WarehouseGridSimulation.Wes.Services
{
    public class WesTaskOperationResult
    {
        public bool Success { get; set; }
        public WesTask Task { get; set; }
        public string ErrorMessage { get; set; }
        public bool IsConflict { get; set; }

        public static WesTaskOperationResult Ok(WesTask task) =>
            new WesTaskOperationResult { Success = true, Task = task };

        public static WesTaskOperationResult Conflict(string message) =>
            new WesTaskOperationResult { Success = false, IsConflict = true, ErrorMessage = message };

        public static WesTaskOperationResult Fail(string message) =>
            new WesTaskOperationResult { Success = false, ErrorMessage = message };
    }

    public interface IWesTaskService
    {
        Task<WesTaskOperationResult> CreateTaskAsync(CreateTaskRequest request, CancellationToken cancellationToken = default);
        WesTask GetTask(string taskId);
        IReadOnlyList<WesTask> GetAllTasks();
        int ClearCompletedTasks();
    }
}
