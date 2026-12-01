using System;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;

namespace WarehouseGridSimulation.Core.Robots
{
    /// <summary>
    /// 机器人人工控制与接管调度服务 (ManualControlService)。
    /// 职责：
    /// 1. 负责手动控制（键盘 W/A/S/D / 方向键）指令的权限校验与排队下发；
    /// 2. 管理单机/多机场景下的人工接管（Manual Override）状态机与安全切入/切出；
    /// 3. 在退出人工控制时协调小车几何中心归正对准并分发就绪事件；
    /// 4. 驱动人工控制小车在仿真步进中的物理包络锁同步。
    /// </summary>
    public class ManualControlService
    {
        /// <summary>
        /// 当机器人完成退出手动控制并平稳停准于栅格几何中心时触发。
        /// 参数：(robotId: 机器人编号, confirmedGrid: 最终确认为合法的网格坐标)。
        /// </summary>
        public event Action<int, GridPoint> ManualOverrideExitConfirmed;

        /// <summary>
        /// 查询指定机器人是否处于人工接管状态。
        /// </summary>
        public bool IsManualOverrideActive(int robotId, RobotManager robotManager)
        {
            return robotManager != null && robotManager.IsManualOverrideActive(robotId);
        }

        /// <summary>
        /// 查询指定机器人是否正在等待退出人工控制后的栅格确认归正。
        /// </summary>
        public bool IsManualExitAwaitingConfirmation(int robotId, RobotManager robotManager)
        {
            return robotManager != null && robotManager.IsManualExitAwaitingConfirmation(robotId);
        }

        /// <summary>
        /// 将人工控制信号排入引擎命令队列，避免 UI 线程直接修改物理状态。
        /// </summary>
        public bool QueueManualDriveCommand(int robotId, ManualDriveAction action, bool active, SimulationEngine engine)
        {
            if (engine == null) return false;
            if (!engine.RobotManager.CanManualDrive(robotId)) return false;

            engine.EnqueueCommand(() =>
            {
                engine.RobotManager.ApplyManualDriveCommand(
                    robotId,
                    action,
                    active,
                    engine.IsRunning && !engine.IsPaused,
                    engine.Start);
            });
            return true;
        }

        /// <summary>
        /// 取消自动路径并将指定机器人切换为人工接管状态。
        /// </summary>
        public bool EnterManualOverride(int robotId, SimulationEngine engine)
        {
            if (engine == null) return false;
            return engine.RobotManager.EnterManualOverride(
                robotId,
                engine.ReservationManager,
                engine.TrafficCoordinator,
                () => engine.PublishSnapshot());
        }

        /// <summary>
        /// 制动指定机器人并进入退出归正阶段，使其平稳停稳并恢复接收后续自动路径的资格。
        /// </summary>
        public bool ExitManualOverride(int robotId, SimulationEngine engine)
        {
            if (engine == null) return false;
            return engine.RobotManager.ExitManualOverride(
                robotId,
                engine.ReservationManager,
                engine.TrafficCoordinator,
                engine.Map,
                () => engine.PublishSnapshot());
        }

        /// <summary>
        /// 在引擎每物理步中，处理人工接管车辆或退出归正车辆的物理包络锁同步。
        /// 若小车由人工控制逻辑处理，返回 true，供主循环跳过后续自动路径占用处理。
        /// </summary>
        public bool HandleManualRobotTick(SimulatedRobot robot, SimulationEngine engine)
        {
            if (robot == null || engine == null) return false;

            if (engine.RobotManager.ManualOverrideRobotIds.Contains(robot.Id))
            {
                engine.TrafficCoordinator.SynchronizeManualOverrideReservation(robot, engine.ReservationManager);
                return true;
            }

            if (engine.RobotManager.ManualExitAwaitingConfirmationRobotIds.Contains(robot.Id))
            {
                engine.TrafficCoordinator.SynchronizeManualExitReservation(
                    robot,
                    engine.RobotManager.MotionControllers,
                    engine.ReservationManager,
                    engine.Map,
                    engine.RobotManager.ManualExitAwaitingConfirmationRobotIds,
                    (id, grid) => ManualOverrideExitConfirmed?.Invoke(id, grid),
                    () => engine.PublishSnapshot());
                return true;
            }

            return false;
        }
    }
}
