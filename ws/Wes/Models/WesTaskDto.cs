using System;

namespace WarehouseGridSimulation.Wes.Models
{
    /// <summary>
    /// 对外展示与接口传输的数据传输对象。
    /// </summary>
    public class WesTaskDto
    {
        public string TaskId { get; set; }
        public string TaskType { get; set; }
        public string Source { get; set; }
        public string Destination { get; set; }
        public string Status { get; set; }
        public string ErrorMessage { get; set; }
        public DateTime CreatedAt { get; set; }
        public DateTime UpdatedAt { get; set; }
        public DateTime? ArrivedAtPickAt { get; set; }
        public double? WaitDurationSeconds { get; set; }

        public static WesTaskDto FromEntity(WesTask entity)
        {
            if (entity == null) return null;
            double? waitDuration = entity.ArrivedAtPickAt.HasValue
                ? Math.Max(0.0, (entity.ArrivedAtPickAt.Value - entity.CreatedAt).TotalSeconds)
                : null;
            return new WesTaskDto
            {
                TaskId = entity.TaskId,
                TaskType = entity.TaskType,
                Source = entity.Source,
                Destination = entity.Destination,
                Status = entity.Status.ToString(),
                ErrorMessage = entity.ErrorMessage,
                CreatedAt = entity.CreatedAt,
                UpdatedAt = entity.UpdatedAt,
                ArrivedAtPickAt = entity.ArrivedAtPickAt,
                WaitDurationSeconds = waitDuration
            };
        }
    }
}
