namespace WarehouseGridSimulation.Wes.Models
{
    /// <summary>
    /// WES 任务业务状态。
    /// 遵循第一版最小状态集合：Pending、Running、Completed、Failed。
    /// </summary>
    public enum WesTaskStatus
    {
        Pending = 0,
        Running = 1,
        Completed = 2,
        Failed = 3
    }
}
