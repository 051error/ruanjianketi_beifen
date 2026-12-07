using System;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Motion;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Robots;

namespace WarehouseGridSimulation.Core.Tasks
{
    /// <summary>
    /// 任务管理器 (TaskManager)。
    /// 负责：
    /// 1. 任务创建与队列管理；
    /// 2. 最近空闲机器人智能分配；
    /// 3. 可达性校验与不可达失败处理；
    /// 4. 模拟上货/卸货等待时长，严禁到达后直接瞬间完成；
    /// 5. 任务全生命周期推进。
    /// </summary>
    public class TaskManager
    {
        private readonly object _lock = new object();
        private readonly List<WarehouseTask> _tasks = new List<WarehouseTask>();
        private readonly Dictionary<string, WarehouseTask> _tasksByExternalId = new Dictionary<string, WarehouseTask>(StringComparer.OrdinalIgnoreCase);
        private int _nextTaskId = 1;

        public IReadOnlyList<WarehouseTask> Tasks
        {
            get
            {
                lock (_lock)
                {
                    return _tasks.ToList();
                }
            }
        }

        public event Action<WarehouseTask> TaskStatusChanged;
        public event Action<WarehouseTask, string> TaskFailed;

        public void Clear()
        {
            lock (_lock)
            {
                _tasks.Clear();
                _tasksByExternalId.Clear();
                _nextTaskId = 1;
            }
        }

        public WarehouseTask CreateTask(Station pickStation, Station dropStation, int priority = 1, string externalTaskId = null)
        {
            if (pickStation == null) throw new ArgumentNullException(nameof(pickStation));
            if (dropStation == null) throw new ArgumentNullException(nameof(dropStation));

            WarehouseTask task;
            lock (_lock)
            {
                task = new WarehouseTask(_nextTaskId++, pickStation, dropStation, priority, externalTaskId);
                _tasks.Add(task);
                _tasksByExternalId[task.ExternalTaskId] = task;
            }
            TaskStatusChanged?.Invoke(task);
            return task;
        }

        /// <summary>
        /// 遵循幂等性规则创建或获取搬运任务：
        /// 1. 若外部 TaskId 已存在且起点终点一致，返回已有任务（幂等成功）；
        /// 2. 若外部 TaskId 已存在但内容不一致，返回冲突失败；
        /// 3. 若不存在，创建新任务并入队。
        /// </summary>
        public bool TryCreateOrGetTask(
            Station pickStation,
            Station dropStation,
            string externalTaskId,
            int priority,
            out WarehouseTask task,
            out string conflictReason)
        {
            if (pickStation == null) throw new ArgumentNullException(nameof(pickStation));
            if (dropStation == null) throw new ArgumentNullException(nameof(dropStation));

            conflictReason = null;
            bool isNew = false;

            lock (_lock)
            {
                if (!string.IsNullOrWhiteSpace(externalTaskId) && _tasksByExternalId.TryGetValue(externalTaskId, out var existing))
                {
                    bool sameContent = existing.PickStation.Id == pickStation.Id &&
                                       existing.DropStation.Id == dropStation.Id;

                    if (sameContent)
                    {
                        task = existing;
                        return true;
                    }

                    task = existing;
                    conflictReason = $"任务 ID '{externalTaskId}' 已存在但起点/终点不匹配 (已存在: {existing.PickStation.Name}->{existing.DropStation.Name}, 本次: {pickStation.Name}->{dropStation.Name})";
                    return false;
                }

                task = new WarehouseTask(_nextTaskId++, pickStation, dropStation, priority, externalTaskId);
                _tasks.Add(task);
                _tasksByExternalId[task.ExternalTaskId] = task;
                isNew = true;
            }

            if (isNew)
            {
                TaskStatusChanged?.Invoke(task);
            }
            return true;
        }

        /// <summary>
        /// 根据外部全局 TaskId 查询搬运任务。
        /// </summary>
        public WarehouseTask GetTaskByExternalId(string externalTaskId)
        {
            if (string.IsNullOrWhiteSpace(externalTaskId)) return null;
            lock (_lock)
            {
                return _tasksByExternalId.TryGetValue(externalTaskId, out var task) ? task : null;
            }
        }

        /// <summary>
        /// 轮询并分配待处理任务至最近的空闲机器人。
        /// </summary>
        public void AssignPendingTasks(
            IReadOnlyList<SimulatedRobot> robots,
            GridMap map,
            IPathPlanner planner,
            Action<SimulatedRobot, WarehouseTask, IReadOnlyList<GridPoint>> onTaskAssigned)
        {
            List<WarehouseTask> pendingTasks;
            lock (_lock)
            {
                pendingTasks = _tasks.Where(t => t.Status == TaskStatus.Pending).OrderByDescending(t => t.Priority).ToList();
            }
            if (pendingTasks.Count == 0) return;

            foreach (var task in pendingTasks)
            {
                // 寻找没有分配任务且没有载货的空闲机器人
                var availableRobots = robots.Where(r => r.CurrentTaskId == null && !r.HasCargo).ToList();
                if (availableRobots.Count == 0) break;

                // 按曼哈顿距离选取最近的机器人
                SimulatedRobot bestRobot = null;
                int bestDist = int.MaxValue;
                IReadOnlyList<GridPoint> bestPath = null;

                foreach (var robot in availableRobots)
                {
                    int dist = robot.GridPosition.ManhattanDistance(task.PickStation.Position);
                    if (dist < bestDist)
                    {
                        // 校验可达性 (自动绕开其他停泊闲置的机器人)
                        var planResult = planner.PlanPath(map, robot.GridPosition, task.PickStation.Position, pt =>
                            pt != task.PickStation.Position && robots.Any(rb => rb.Id != robot.Id && rb.GridPosition == pt && rb.CurrentTaskId == null));
                        if (planResult.Success)
                        {
                            bestDist = dist;
                            bestRobot = robot;
                            bestPath = planResult.Path;
                        }
                    }
                }

                if (bestRobot != null && bestPath != null)
                {
                    task.AssignedRobotId = bestRobot.Id;
                    task.Status = TaskStatus.MovingToPick;
                    bestRobot.CurrentTaskId = task.Id;

                    TaskStatusChanged?.Invoke(task);
                    onTaskAssigned?.Invoke(bestRobot, task, bestPath);
                }
                else
                {
                    // 无法从任何可用车规划到上货点，若所有车都不可达，检查上货点本身是否连通
                    bool startBlocked = map.IsObstacle(task.PickStation.Position);
                    if (startBlocked)
                    {
                        task.Status = TaskStatus.Failed;
                        task.FailureReason = $"上货点 {task.PickStation.Name} 处于不可通行区域";
                        TaskFailed?.Invoke(task, task.FailureReason);
                        TaskStatusChanged?.Invoke(task);
                    }
                }
            }
        }

        /// <summary>
        /// 单步更新进行中任务的等待时间与状态转换。
        /// </summary>
        public void UpdateActiveTasks(
            float dt,
            IReadOnlyList<SimulatedRobot> robots,
            GridMap map,
            IPathPlanner planner,
            Action<SimulatedRobot, WarehouseTask, IReadOnlyList<GridPoint>> onProceedToDrop,
            Action<SimulatedRobot, WarehouseTask> onTaskCompleted)
        {
            List<WarehouseTask> activeTasks;
            lock (_lock)
            {
                activeTasks = _tasks.Where(t => t.Status != TaskStatus.Pending &&
                                                t.Status != TaskStatus.Completed &&
                                                t.Status != TaskStatus.Failed).ToList();
            }

            foreach (var task in activeTasks)
            {
                var robot = robots.FirstOrDefault(r => r.Id == task.AssignedRobotId);
                if (robot == null) continue;

                switch (task.Status)
                {
                    case TaskStatus.WaitingPick:
                        // 等待模拟上货时长
                        task.WaitTimer += dt;
                        if (task.WaitTimer >= task.LoadingTimeSeconds)
                        {
                            // 模拟上货完成，装载货物
                            robot.HasCargo = true;
                            task.WaitTimer = 0f;

                            // 规划前往卸货点的路径 (自动绕开其他停泊闲置的机器人)
                            var planResult = planner.PlanPath(map, robot.GridPosition, task.DropStation.Position, pt =>
                                pt != task.DropStation.Position && robots.Any(rb => rb.Id != robot.Id && rb.GridPosition == pt && rb.CurrentTaskId == null));
                            if (planResult.Success)
                            {
                                task.Status = TaskStatus.MovingToDrop;
                                TaskStatusChanged?.Invoke(task);
                                onProceedToDrop?.Invoke(robot, task, planResult.Path);
                            }
                            else
                            {
                                // 卸货点不可达，标记任务失败
                                task.Status = TaskStatus.Failed;
                                task.FailureReason = $"无法到达卸货点 {task.DropStation.Name}: {planResult.ErrorMessage}";
                                robot.CurrentTaskId = null;
                                TaskFailed?.Invoke(task, task.FailureReason);
                                TaskStatusChanged?.Invoke(task);
                            }
                        }
                        break;

                    case TaskStatus.WaitingDrop:
                        // 等待模拟卸货时长
                        task.WaitTimer += dt;
                        if (task.WaitTimer >= task.UnloadingTimeSeconds)
                        {
                            // 模拟卸货完成，卸下货物
                            robot.HasCargo = false;
                            task.Status = TaskStatus.Completed;
                            robot.CurrentTaskId = null;
                            task.WaitTimer = 0f;

                            TaskStatusChanged?.Invoke(task);
                            onTaskCompleted?.Invoke(robot, task);
                        }
                        break;
                }
            }
        }

        public bool HandleDestinationArrival(SimulatedRobot robot, MotionController controller, Action<string> logAction)
        {
            // 处理机器人到达终点时的搬运任务状态转移与路径清空。
            // robot: 到达终点的机器人实体; controller: 机器人的底层运动控制器; logAction: 日志输出委托。
            if (robot == null || !robot.CurrentTaskId.HasValue) return false;
            WarehouseTask task;
            lock (_lock)
            {
                task = _tasks.FirstOrDefault(t => t.Id == robot.CurrentTaskId.Value);
            }
            if (task == null) return false;

            if (task.Status == TaskStatus.MovingToPick && robot.GridPosition == task.PickStation.Position)
            {
                task.Status = TaskStatus.WaitingPick;
                controller?.ClearPath();
                logAction?.Invoke($"机器人 #{robot.Id} 到达上货点 {task.PickStation.Name}，停稳等待上货");
                return true;
            }
            if (task.Status == TaskStatus.MovingToDrop && robot.GridPosition == task.DropStation.Position)
            {
                task.Status = TaskStatus.WaitingDrop;
                controller?.ClearPath();
                logAction?.Invoke($"机器人 #{robot.Id} 到达卸货点 {task.DropStation.Name}，停稳等待卸货");
                return true;
            }
            return false;
        }
    }
}
