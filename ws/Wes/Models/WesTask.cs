using System;

namespace WarehouseGridSimulation.Wes.Models
{
    /// <summary>
    /// WES 搬运任务实体。
    /// 第一版仅实现 Move 类型搬运任务。
    /// 内存存储在进程重启后丢失。
    /// </summary>
    public class WesTask
    {
        public string TaskId { get; set; }
        public string TaskType { get; set; } = "Move";
        public string Source { get; set; }
        public string Destination { get; set; }
        public WesTaskStatus Status { get; set; } = WesTaskStatus.Pending;
        public string ErrorMessage { get; set; }
        public DateTime CreatedAt { get; set; } = DateTime.UtcNow;
        public DateTime UpdatedAt { get; set; } = DateTime.UtcNow;
        public DateTime? ArrivedAtPickAt { get; set; }

        public WesTask() { }

        public WesTask(string taskId, string source, string destination, string taskType = "Move")
        {
            TaskId = taskId;
            Source = source;
            Destination = destination;
            TaskType = string.IsNullOrWhiteSpace(taskType) ? "Move" : taskType;
            Status = WesTaskStatus.Pending;
            CreatedAt = DateTime.UtcNow;
            UpdatedAt = DateTime.UtcNow;
        }
    }
}
