using System;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Motion;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Traffic;

namespace WarehouseGridSimulation.Core.Robots
{
    /// <summary>
    /// 机器人实体与控制器管理器 (RobotManager)。
    /// 负责管理机群实体仓储、专属运动控制器映射、异步路径会话版本以及人工驾驶接管状态机。
    /// </summary>
    public class RobotManager
    {
        public IReadOnlyList<SimulatedRobot> Robots => _robots;
        public IReadOnlyDictionary<int, MotionController> MotionControllers => _robots.ToDictionary(r => r.Id, r => r.Controller);
        public ISet<int> ManualOverrideRobotIds => _manualOverrideRobotIds;
        public ISet<int> ManualExitAwaitingConfirmationRobotIds => _manualExitAwaitingConfirmationRobotIds;

        private readonly List<SimulatedRobot> _robots = new List<SimulatedRobot>();
        private readonly Dictionary<int, long> _robotPathSessionVersions = new Dictionary<int, long>();
        private readonly Dictionary<int, NavigationConstraint> _navigationConstraints = new Dictionary<int, NavigationConstraint>();
        private readonly HashSet<int> _manualOverrideRobotIds = new HashSet<int>();
        private readonly HashSet<int> _manualExitAwaitingConfirmationRobotIds = new HashSet<int>();

        public void AddRobot(SimulatedRobot robot, GridReservationManager reservationManager, TrafficCoordinator trafficCoordinator)
        {
            // 向机群管理器注册单个机器人实体与关联运动控制器。
            // robot: 待添加的仿真机器人实体; reservationManager: 栅格预约管理器; trafficCoordinator: 交通协调器。
            if (robot == null) throw new ArgumentNullException(nameof(robot));
            _robots.Add(robot);
            _robotPathSessionVersions[robot.Id] = 0;
            _navigationConstraints.Remove(robot.Id);
            trafficCoordinator?.ResetProgressWatchdog(robot.Id);
            reservationManager?.RegisterRobotInitialGrid(robot.Id, robot.GridPosition);
        }

        public void SetRobots(IEnumerable<SimulatedRobot> robots, GridReservationManager reservationManager, TrafficCoordinator trafficCoordinator)
        {
            // 重新批量部署并配置仿真机群。
            // robots: 待注入的仿真机器人集合。
            Clear();
            trafficCoordinator?.Clear();
            reservationManager?.Clear();
            if (robots != null)
            {
                foreach (var r in robots)
                {
                    r.HasCollided = false;
                    _robots.Add(r);
                    reservationManager?.RegisterRobotInitialGrid(r.Id, r.GridPosition);
                }
            }
        }

        public void Clear()
        {
            // 清空所有注册的机器人、运动控制器、路径会话版本及人工接管状态集合。
            _robots.Clear();
            _robotPathSessionVersions.Clear();
            _navigationConstraints.Clear();
            _manualOverrideRobotIds.Clear();
            _manualExitAwaitingConfirmationRobotIds.Clear();
        }

        public bool RemoveRobot(int robotId)
        {
            // 从机群管理器移除指定编号的机器人实体。
            // robotId: 目标机器人编号。
            var robot = GetRobot(robotId);
            if (robot == null) return false;
            _robots.Remove(robot);
            _robotPathSessionVersions.Remove(robotId);
            _navigationConstraints.Remove(robotId);
            _manualOverrideRobotIds.Remove(robotId);
            _manualExitAwaitingConfirmationRobotIds.Remove(robotId);
            return true;
        }

        public SimulatedRobot GetRobot(int robotId)
        {
            // 获取指定编号的机器人实体对象。
            // robotId: 目标机器人全局唯一编号。
            return _robots.FirstOrDefault(r => r.Id == robotId);
        }

        public MotionController GetMotionController(int robotId)
        {
            // 获取指定机器人关联的底层运动控制器实例。
            return GetRobot(robotId)?.Controller;
        }

        public void SetNavigationConstraint(int robotId, NavigationConstraint constraint) { if (constraint == null) _navigationConstraints.Remove(robotId); else _navigationConstraints[robotId] = constraint; }

        public NavigationConstraint GetNavigationConstraint(int robotId) => _navigationConstraints.TryGetValue(robotId, out var constraint) ? constraint : null;

        public long GetRobotPathSessionVersion(int robotId)
        {
            // 获取指定机器人当前自动路径会话版本。
            return _robotPathSessionVersions.TryGetValue(robotId, out long version) ? version : -1;
        }

        public void AdvanceRobotPathSessionVersion(int robotId)
        {
            // 递增机器人路径会话版本以使旧的异步规划结果失效。
            _robotPathSessionVersions.TryGetValue(robotId, out long version);
            _robotPathSessionVersions[robotId] = version + 1;
        }

        public bool IsManualOverrideActive(int robotId)
        {
            // 查询指定机器人是否处于人工接管状态。
            return _manualOverrideRobotIds.Contains(robotId);
        }

        public bool IsManualExitAwaitingConfirmation(int robotId)
        {
            // 查询指定机器人是否正在等待退出人工控制后的栅格确认。
            return _manualExitAwaitingConfirmationRobotIds.Contains(robotId);
        }

        public bool CanManualDrive(int robotId)
        {
            // 判断当前机器人是否允许接收人工驾驶指令。
            if (GetRobot(robotId) == null) return false;
            if (_robots.Count > 1 && !_manualOverrideRobotIds.Contains(robotId)) return false;
            return true;
        }

        public void ApplyManualDriveCommand(int robotId, ManualDriveAction action, bool active, bool isRunningOrPaused, Action startAction)
        {
            // 在引擎时序内执行单次人工控制信号。
            // action: 人工控制动作; active: 动作是否处于按下状态; isRunningOrPaused: 当前引擎是否处于运行中且未暂停; startAction: 启动仿真引擎的委托。
            var robot = GetRobot(robotId);
            if (robot == null || (_robots.Count > 1 && !_manualOverrideRobotIds.Contains(robotId))) return;
            if (!active)
            {
                robot.ExecuteCommand(RobotCommand.Brake());
                return;
            }
            if (action == ManualDriveAction.Forward && Math.Abs(robot.AngularVelocity) <= 0.02f) robot.ExecuteCommand(RobotCommand.MoveForward);
            if (action == ManualDriveAction.TurnLeft && robot.LinearVelocity <= robot.Config.SpeedTolerance) robot.ExecuteCommand(RobotCommand.Rotate(-float.MaxValue));
            if (action == ManualDriveAction.TurnRight && robot.LinearVelocity <= robot.Config.SpeedTolerance) robot.ExecuteCommand(RobotCommand.Rotate(float.MaxValue));
            if (!isRunningOrPaused) startAction?.Invoke();
        }

        public bool EnterManualOverride(int robotId, GridReservationManager reservationManager, TrafficCoordinator trafficCoordinator, Action requestSnapshot)
        {
            // 取消自动路径并将指定机器人切换为人工接管状态。
            // requestSnapshot: 请求发布最新快照的委托。
            var robot = GetRobot(robotId);
            if (robot == null) return false;
            robot.Controller.ClearPath();
            AdvanceRobotPathSessionVersion(robotId);
            reservationManager?.ReleaseRobotReservations(robotId, robot.ConfirmedGrid);
            _manualExitAwaitingConfirmationRobotIds.Remove(robotId);
            trafficCoordinator?.RemoveManualExitStartConfirmedGrid(robotId);
            trafficCoordinator?.SynchronizeManualOverrideReservation(robot, reservationManager);
            robot.ExecuteCommand(RobotCommand.Brake());
            _manualOverrideRobotIds.Add(robotId);
            requestSnapshot?.Invoke();
            return true;
        }

        public bool ExitManualOverride(int robotId, GridReservationManager reservationManager, TrafficCoordinator trafficCoordinator, GridMap map, Action requestSnapshot)
        {
            // 制动指定机器人并恢复其接收后续自动路径的资格。
            // map: 当前网格地图模型。
            var robot = GetRobot(robotId);
            if (robot == null) return false;
            robot.ExecuteCommand(RobotCommand.Brake());
            robot.Controller.ClearPath();
            AdvanceRobotPathSessionVersion(robotId);
            trafficCoordinator?.SynchronizePhysicalEnvelopeReservation(robot, reservationManager, map);
            trafficCoordinator?.SetManualExitStartConfirmedGrid(robotId, robot.ConfirmedGrid);
            robot.Controller.SetPath(new[] { robot.ConfirmedGrid }, initialAuthorizedIndex: 0, startTargetIndex: 0);
            _manualExitAwaitingConfirmationRobotIds.Add(robotId);
            trafficCoordinator?.RemoveManualOverride(robotId);
            _manualOverrideRobotIds.Remove(robotId);
            requestSnapshot?.Invoke();
            return true;
        }
    }
}
