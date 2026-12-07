namespace WarehouseGridSimulation.Wes.Models
{
    /// <summary>
    /// 创建搬运任务请求载荷。
    /// </summary>
    public class CreateTaskRequest
    {
        /// <summary>
        /// 外部指定的全局任务唯一标识。若为空则由 WES 自动生成。
        /// </summary>
        public string TaskId { get; set; }

        /// <summary>
        /// 搬运起点（支持站点名称如 "上货区" 或数字 ID 如 "1"）。
        /// </summary>
        public string Source { get; set; }

        /// <summary>
        /// 搬运终点（支持站点名称如 "卸货区-1" 或数字 ID 如 "2"）。
        /// </summary>
        public string Destination { get; set; }

        /// <summary>
        /// 任务类型（第一版固定为 Move）。
        /// </summary>
        public string TaskType { get; set; } = "Move";
    }
}
