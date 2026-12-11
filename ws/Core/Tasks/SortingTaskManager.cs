using System;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Traffic;

namespace WarehouseGridSimulation.Core.Tasks
{
    /// <summary>
    /// 分拣任务池实现。待分配、执行中与已结束任务统一存放，并通过状态区分；
    /// 对外仅暴露快照，UI 线程读取时与引擎线程写入通过锁互斥。
    /// </summary>
    public class SortingTaskManager : ISortingTaskManager
    {
        private static readonly Dictionary<SortingTaskStatus, SortingTaskStatus[]> AllowedTransitions = new Dictionary<SortingTaskStatus, SortingTaskStatus[]>
        {
            [SortingTaskStatus.MovingToWait] = new[] { SortingTaskStatus.MovingToPick },
            [SortingTaskStatus.MovingToPick] = new[] { SortingTaskStatus.Loading },
            [SortingTaskStatus.Loading] = new[] { SortingTaskStatus.MovingToDrop },
            [SortingTaskStatus.MovingToDrop] = new[] { SortingTaskStatus.Unloading },
            [SortingTaskStatus.Unloading] = new[] { SortingTaskStatus.Completed },
        };

        private readonly object _sync = new object();
        private readonly Dictionary<int, SortingTask> _tasks = new Dictionary<int, SortingTask>();
        private readonly Dictionary<string, SortingTask> _tasksByExternalId = new Dictionary<string, SortingTask>(StringComparer.OrdinalIgnoreCase);
        private readonly StationOccupancyLockManager _lockManager = new StationOccupancyLockManager();
        private int _nextTaskId = 1;

        public StationOccupancyLockManager LockManager => _lockManager;

        public float DefaultLoadingDuration { get; private set; } = 2.0f;
        public float DefaultUnloadingDuration { get; private set; } = 2.0f;

        public void SetStationDurations(float loadingSeconds, float unloadingSeconds)
        {
            lock (_sync)
            {
                DefaultLoadingDuration = Math.Max(0.0f, loadingSeconds);
                DefaultUnloadingDuration = Math.Max(0.0f, unloadingSeconds);

                foreach (var task in _tasks.Values)
                {
                    if (task.Status != SortingTaskStatus.Completed && task.Status != SortingTaskStatus.Failed)
                    {
                        task.LoadingDurationRequired = DefaultLoadingDuration;
                        task.UnloadingDurationRequired = DefaultUnloadingDuration;
                    }
                }
            }
        }

        public IReadOnlyList<SortingTaskSnapshot> GetSnapshots()
        {
            // 获取任务池当前所有任务的只读不可变快照。
            lock (_sync)
            {
                return _tasks.Values
                    .OrderBy(t => t.TaskId)
                    .Select(t => new SortingTaskSnapshot(t))
                    .ToList();
            }
        }

        public SortingTaskSnapshot Enqueue(Station pickStation, Station dropStation, CargoType cargo, string cargoCode, int priority, double now)
        {
            // 向任务池新增一条待分配分拣任务。
            // pickStation: 上货站点实体; dropStation: 卸货站点实体; cargo: 货物种类; cargoCode: SKU条码; priority: 任务优先级; now: 当前仿真时间戳。
            if (pickStation == null) throw new ArgumentNullException(nameof(pickStation));
            if (dropStation == null) throw new ArgumentNullException(nameof(dropStation));

            lock (_sync)
            {
                var task = new SortingTask(_nextTaskId++, pickStation, dropStation, cargo, cargoCode, priority, now)
                {
                    LoadingDurationRequired = DefaultLoadingDuration,
                    UnloadingDurationRequired = DefaultUnloadingDuration
                };
                _tasks[task.TaskId] = task;
                if (!string.IsNullOrWhiteSpace(task.ExternalTaskId))
                {
                    _tasksByExternalId[task.ExternalTaskId] = task;
                }
                return new SortingTaskSnapshot(task);
            }
        }

        public bool TryCreateOrGetTask(
            Station pickStation,
            Station dropStation,
            string externalTaskId,
            int priority,
            double now,
            out SortingTaskSnapshot task,
            out string conflictReason)
        {
            if (pickStation == null) throw new ArgumentNullException(nameof(pickStation));
            if (dropStation == null) throw new ArgumentNullException(nameof(dropStation));

            conflictReason = null;

            lock (_sync)
            {
                if (!string.IsNullOrWhiteSpace(externalTaskId) && _tasksByExternalId.TryGetValue(externalTaskId, out var existing))
                {
                    bool sameContent = existing.PickStation.Id == pickStation.Id &&
                                       existing.DropStation.Id == dropStation.Id;

                    if (sameContent)
                    {
                        task = new SortingTaskSnapshot(existing);
                        return true;
                    }

                    task = new SortingTaskSnapshot(existing);
                    conflictReason = $"任务 ID '{externalTaskId}' 已存在但起点/终点不匹配 (已存在: {existing.PickStation.Name}->{existing.DropStation.Name}, 本次: {pickStation.Name}->{dropStation.Name})";
                    return false;
                }

                // 外部任务默认优先级较高 (默认为 10，高于自动随机任务的 1)，确保队首机器人优先执行 WES 下发的任务
                int actualPriority = priority > 1 ? priority : 10;
                var newTask = new SortingTask(
                    _nextTaskId++,
                    pickStation,
                    dropStation,
                    CargoType.StandardBox,
                    externalTaskId,
                    actualPriority,
                    now,
                    externalTaskId)
                {
                    LoadingDurationRequired = DefaultLoadingDuration,
                    UnloadingDurationRequired = DefaultUnloadingDuration
                };

                _tasks[newTask.TaskId] = newTask;
                if (!string.IsNullOrWhiteSpace(newTask.ExternalTaskId))
                {
                    _tasksByExternalId[newTask.ExternalTaskId] = newTask;
                }

                task = new SortingTaskSnapshot(newTask);
                return true;
            }
        }

        public SortingTaskSnapshot GetTaskByExternalId(string externalTaskId)
        {
            if (string.IsNullOrWhiteSpace(externalTaskId)) return null;
            lock (_sync)
            {
                return _tasksByExternalId.TryGetValue(externalTaskId, out var task) ? new SortingTaskSnapshot(task) : null;
            }
        }

        public SortingTaskSnapshot TryAssignNext(int robotId, double now, int? preferredPickStationId = null)
        {
            // 为空闲机器人分配优先级最高的待处理任务，指定上货工位时严格按该工位匹配。
            // robotId: 机器人编号; now: 当前时间戳; preferredPickStationId: 可选的指定上货工位编号。
            lock (_sync)
            {
                if (_tasks.Values.Any(t => t.AssignedRobotId == robotId && IsActive(t.Status)))
                {
                    return null;
                }

                var pendingTasks = _tasks.Values.Where(t => t.Status == SortingTaskStatus.Pending);

                SortingTask next;
                if (preferredPickStationId.HasValue)
                {
                    next = pendingTasks
                        .Where(t => t.PickStation != null && t.PickStation.Id == preferredPickStationId.Value)
                        .OrderByDescending(t => t.Priority)
                        .ThenBy(t => t.TaskId)
                        .FirstOrDefault();
                }
                else
                {
                    next = pendingTasks
                        .OrderByDescending(t => t.Priority)
                        .ThenBy(t => t.TaskId)
                        .FirstOrDefault();
                }

                if (next == null) return null;

                next.AssignedRobotId = robotId;
                next.AssignedTime = now;
                next.Status = SortingTaskStatus.MovingToWait;
                return new SortingTaskSnapshot(next);
            }
        }

        public void Advance(int taskId, SortingTaskStatus next, double now)
        {
            // 推进任务至下一个合法状态并记录关键时间戳。
            // taskId: 任务编号; next: 目标后继状态。
            lock (_sync)
            {
                var task = _tasks[taskId];
                if (!AllowedTransitions.TryGetValue(task.Status, out var allowed) || !allowed.Contains(next))
                {
                    throw new InvalidOperationException($"分拣任务 #{taskId} 不允许从 {task.Status} 切换到 {next}");
                }

                task.Status = next;
                if (next == SortingTaskStatus.Completed)
                {
                    task.CompletedTime = now;
                }
            }
        }

        public void Fail(int taskId, string reason, double now)
        {
            // 将指定任务标记为失败终态并记录失败原因。
            // reason: 失败原因说明。
            lock (_sync)
            {
                var task = _tasks[taskId];
                if (task.Status == SortingTaskStatus.Completed || task.Status == SortingTaskStatus.Failed)
                {
                    throw new InvalidOperationException($"分拣任务 #{taskId} 已处于终态 {task.Status}，无法标记失败");
                }

                task.Status = SortingTaskStatus.Failed;
                task.FailureReason = reason;
                task.CompletedTime = now;
            }
        }

        public bool Cancel(int taskId)
        {
            // 取消指定的未分配待处理任务。
            lock (_sync)
            {
                if (!_tasks.TryGetValue(taskId, out var task) || task.Status != SortingTaskStatus.Pending)
                {
                    return false;
                }

                _tasks.Remove(taskId);
                return true;
            }
        }

        public int ClearCompleted()
        {
            // 清理已完成或已失败的历史任务。
            lock (_sync)
            {
                var toRemove = _tasks.Values
                    .Where(t => t.Status == SortingTaskStatus.Completed || t.Status == SortingTaskStatus.Failed)
                    .Select(t => t.TaskId)
                    .ToList();

                foreach (var id in toRemove)
                {
                    if (_tasks.TryGetValue(id, out var t))
                    {
                        if (!string.IsNullOrWhiteSpace(t.ExternalTaskId))
                        {
                            _tasksByExternalId.Remove(t.ExternalTaskId);
                        }
                        _tasks.Remove(id);
                    }
                }
                return toRemove.Count;
            }
        }

        public void TickStationDwell(float dt, SimulatedRobot robot, double now)
        {
            // 推进机器人在工位上的停稳与倒计时作业（上货/卸货滿2.0秒）。
            // dt: 仿真物理时间步进秒数; robot: 当前执行任务的机器人实体。
            if (robot == null) return;

            lock (_sync)
            {
                var task = _tasks.Values.FirstOrDefault(t => t.AssignedRobotId == robot.Id && IsActive(t.Status));
                if (task == null) return;

                if (task.Status == SortingTaskStatus.Loading)
                {
                    if (robot.ConfirmedGrid == task.PickStation.Position &&
                        robot.LinearVelocity <= 0.01f &&
                        Math.Abs(robot.AngularVelocity) <= 0.05f)
                    {
                        task.CurrentStationTimer += dt;
                        if (task.CurrentStationTimer >= task.LoadingDurationRequired)
                        {
                            robot.HasCargo = true;
                            task.CurrentStationTimer = 0f;
                            task.Status = SortingTaskStatus.MovingToDrop;
                        }
                    }
                }
                else if (task.Status == SortingTaskStatus.Unloading)
                {
                    if (robot.ConfirmedGrid == task.DropStation.Position &&
                        robot.LinearVelocity <= 0.01f &&
                        Math.Abs(robot.AngularVelocity) <= 0.05f)
                    {
                        task.CurrentStationTimer += dt;
                        if (task.CurrentStationTimer >= task.UnloadingDurationRequired)
                        {
                            robot.HasCargo = false;
                            task.CurrentStationTimer = 0f;
                            task.Status = SortingTaskStatus.Completed;
                            task.CompletedTime = now;
                        }
                    }
                }
            }
        }

        public void CheckStationExitAndReleaseLock(SimulatedRobot robot)
        {
            // 检测小车是否已确认离开原上货或卸货工位栅格并在脱离后释放工位独占锁。
            if (robot == null) return;

            lock (_sync)
            {
                var tasks = _tasks.Values.Where(t => t.AssignedRobotId == robot.Id).ToList();
                foreach (var task in tasks)
                {
                    // 仅当小车处于装货完毕送往卸货区阶段 (MovingToDrop)，且小车已完全离开上货口物理栅格时，才释放上货工位锁
                    if (task.Status == SortingTaskStatus.MovingToDrop)
                    {
                        if (robot.ConfirmedGrid != task.PickStation.Position)
                        {
                            _lockManager.ReleaseLock(task.PickStation.Id, robot.Id);
                        }
                    }

                    // 仅当小车处于已完成阶段 (Completed)，且小车已离开卸货口物理栅格时，才释放卸货工位锁
                    if (task.Status == SortingTaskStatus.Completed)
                    {
                        if (robot.ConfirmedGrid != task.DropStation.Position)
                        {
                            _lockManager.ReleaseLock(task.DropStation.Id, robot.Id);
                        }
                    }
                }
            }
        }

        public void Reset()
        {
            // 彻底清空任务池所有任务并清空所有工位独占锁。
            lock (_sync)
            {
                _tasks.Clear();
                _tasksByExternalId.Clear();
                _lockManager.Clear();
                _nextTaskId = 1;
            }
        }

        private static bool IsActive(SortingTaskStatus status) =>
            status != SortingTaskStatus.Pending && status != SortingTaskStatus.Completed && status != SortingTaskStatus.Failed;
    }
}
