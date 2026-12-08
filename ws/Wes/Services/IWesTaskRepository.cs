using System.Collections.Generic;
using WarehouseGridSimulation.Wes.Models;

namespace WarehouseGridSimulation.Wes.Services
{
    /// <summary>
    /// WES 任务仓储抽象接口。
    /// 第一版采用内存存储，进程重启后任务记录会丢失。后续可平滑扩展为持久化存储。
    /// </summary>
    public interface IWesTaskRepository
    {
        WesTask GetById(string taskId);
        IReadOnlyList<WesTask> GetAll();
        bool TryAdd(WesTask task);
        void Update(WesTask task);
        void Clear();
        int ClearCompleted();
    }
}
