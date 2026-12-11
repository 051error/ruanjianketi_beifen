using System.Collections.Generic;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Traffic;

namespace WarehouseGridSimulation.Core.Tasks
{
    /// <summary>
    /// 分拣任务池抽象，便于后续替换不同的分配策略。
    /// </summary>
    public interface ISortingTaskManager
    {
        StationOccupancyLockManager LockManager { get; }

        IReadOnlyList<SortingTaskSnapshot> GetSnapshots();

        SortingTaskSnapshot Enqueue(Station pickStation, Station dropStation, CargoType cargo, string cargoCode, int priority, double now);

        /// <summary>
        /// 遵循幂等性规则创建或获取分拣搬运任务：
        /// 1. 若外部 TaskId 已存在且起点终点一致，返回已有任务（幂等成功）；
        /// 2. 若外部 TaskId 已存在但内容不一致，返回冲突失败；
        /// 3. 若不存在，创建新任务并入队。
        /// </summary>
        bool TryCreateOrGetTask(
            Station pickStation,
            Station dropStation,
            string externalTaskId,
            int priority,
            double now,
            out SortingTaskSnapshot task,
            out string conflictReason);

        /// <summary>
        /// 根据外部全局 TaskId 查询分拣任务快照。
        /// </summary>
        SortingTaskSnapshot GetTaskByExternalId(string externalTaskId);

        /// <summary>
        /// 将优先级最高（同级按创建顺序）的待分配任务分给机器人；无可分配任务或机器人已有活动任务时返回 null。
        /// 可选指定目标上货工位编号 preferredPickStationId 进行匹配。
        /// </summary>
        SortingTaskSnapshot TryAssignNext(int robotId, double now, int? preferredPickStationId = null);

        void Advance(int taskId, SortingTaskStatus next, double now);

        void Fail(int taskId, string reason, double now);

        /// <summary>
        /// 仅允许取消尚未分配的待处理任务。
        /// </summary>
        bool Cancel(int taskId);

        /// <summary>
        /// 清理已完成或已失败的历史任务。
        /// </summary>
        int ClearCompleted();

        /// <summary>
        /// 推进机器人在工位上的停稳与倒计时作业（上货/卸货滿2.0秒）。
        /// </summary>
        void TickStationDwell(float dt, SimulatedRobot robot, double now);

        /// <summary>
        /// 默认上货作业所需时长 (秒)。
        /// </summary>
        float DefaultLoadingDuration { get; }

        /// <summary>
        /// 默认卸货作业所需时长 (秒)。
        /// </summary>
        float DefaultUnloadingDuration { get; }

        /// <summary>
        /// 动态设置工位作业时间 (秒)，支持上货与卸货时间独立不同，并同步更新当前在途活跃任务。
        /// </summary>
        void SetStationDurations(float loadingSeconds, float unloadingSeconds);

        /// <summary>
        /// 检测小车是否已脱离原上货或卸货工位栅格，并在确认离开后安全释放工位锁。
        /// </summary>
        void CheckStationExitAndReleaseLock(SimulatedRobot robot);

        /// <summary>
        /// 彻底清空任务池中的全部任务并释放所有工位独占锁。
        /// </summary>
        void Reset();
    }
}
