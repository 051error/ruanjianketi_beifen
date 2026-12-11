using System;
using System.Collections.Generic;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Robots;

namespace WarehouseGridSimulation.Core.Motion
{
    /// <summary>
    /// 机器人运动控制器 (MotionController)。
    /// 职责：
    /// 1. 将离散路径节点列表与机器人当前物理位姿转换为机器人支持的基础指令；
    /// 2. 严格遵循控制闭环，禁止直接修改或瞬移机器人坐标；
    /// 3. 管理授权路段终点与停靠判定，包含位置容差与速度容差，有效防止单步超调 (Overshoot)。
    /// </summary>
    public class MotionController
    {
        public int RobotId { get; }
        public IReadOnlyList<GridPoint> CurrentPath { get; private set; }
        public int CurrentTargetIndex { get; private set; }
        public int AuthorizedIndex { get; private set; }
        public GridPoint LastConfirmedGrid { get; private set; }

        public bool HasPath => CurrentPath != null && CurrentPath.Count > 0;
        public bool IsPathCompleted { get; private set; } = true;
        public bool IsAwaitingAuthorization { get; private set; } = false;

        private readonly PidController _dockingPid = new PidController(2.0f, 0.05f, 0.1f, 0f, 0.2f);
        private bool _isTurningAtCorner = false;
        private bool _justCompletedTurn = false;

        public bool ConsumeTurnCompleted()
        {
            // 消费并重置机器人刚刚在拐角点完成转向的状态标志。
            if (_justCompletedTurn)
            {
                _justCompletedTurn = false;
                return true;
            }
            return false;
        }

        public GridPoint? CurrentTargetGrid => (CurrentPath != null && CurrentTargetIndex < CurrentPath.Count)
            ? CurrentPath[CurrentTargetIndex]
            : (GridPoint?)null;

        public MotionController(int robotId)
        {
            // 初始化机器人底层运动控制器。
            // robotId: 目标机器人编号。
            RobotId = robotId;
        }

        public void SetPath(IReadOnlyList<GridPoint> path, int initialAuthorizedIndex = 0, int startTargetIndex = -1)
        {
            // 为机器人配置新的规划路径、初始授权索引与起始目标节点。
            // path: 规划路径节点序列; initialAuthorizedIndex: 初始已获得通行许可的最大路径节点索引; startTargetIndex: 起始目标节点索引。
            CurrentPath = path ?? Array.Empty<GridPoint>();
            if (startTargetIndex >= 0 && startTargetIndex < CurrentPath.Count)
            {
                CurrentTargetIndex = startTargetIndex;
            }
            else
            {
                CurrentTargetIndex = (CurrentPath.Count > 1) ? 1 : 0;
            }
            LastConfirmedGrid = (CurrentPath.Count > 0) ? CurrentPath[0] : GridPoint.Empty;
            AuthorizedIndex = (initialAuthorizedIndex >= 0 && initialAuthorizedIndex < CurrentPath.Count)
                ? initialAuthorizedIndex
                : 0;
            IsPathCompleted = CurrentPath.Count == 0;
            if (CurrentPath.Count == 1 && startTargetIndex == 0)
            {
                IsPathCompleted = false;
            }
            IsAwaitingAuthorization = false;
            _dockingPid.Reset();
        }

        public void AdvanceConfirmedGrid(GridPoint newConfirmedGrid)
        {
            // 更新控制器内部记录的最新确认地标栅格。
            LastConfirmedGrid = newConfirmedGrid;
        }

        public void UpdateAuthorization(int authorizedIndex)
        {
            // 推进更新当前已获得通行授权的最大路径节点索引。
            // authorizedIndex: 最新获准通行的路径节点索引。
            AuthorizedIndex = Math.Min(authorizedIndex, CurrentPath != null ? CurrentPath.Count - 1 : 0);
            IsAwaitingAuthorization = false;
        }

        public void RevokeAuthorizationAfter(int authorizedIndex)
        {
            // 收回超过当前安全位置的预授权路径段，迫使机器人在后续调度周期重新竞争资源。
            // authorizedIndex：保留的最大路径授权索引。
            if (CurrentPath == null || CurrentPath.Count == 0) return;
            AuthorizedIndex = Math.Clamp(authorizedIndex, 0, CurrentPath.Count - 1);
            if (CurrentTargetIndex > AuthorizedIndex)
            {
                IsAwaitingAuthorization = true;
            }
        }

        public void ClearPath()
        {
            // 清空当前控制路径并重置控制状态。
            CurrentPath = Array.Empty<GridPoint>();
            CurrentTargetIndex = 0;
            AuthorizedIndex = 0;
            IsPathCompleted = true;
            IsAwaitingAuthorization = false;
            _isTurningAtCorner = false;
            _justCompletedTurn = false;
            _dockingPid.Reset();
        }

        public static float SnapToOrthogonalHeading(float heading)
        {
            // 将浮点航向角规约对齐至最接近的标准正交四方向之一。
            // heading: 原始浮点航向角弧度值。
            float norm = Pose2D.NormalizeAngle(heading);
            float halfPi = (float)Math.PI * 0.5f;
            float pi = (float)Math.PI;

            if (Math.Abs(norm - 0f) < 0.25f * pi) return 0f;
            if (Math.Abs(norm - halfPi) < 0.25f * pi) return halfPi;
            if (Math.Abs(norm - (-halfPi)) < 0.25f * pi) return -halfPi;
            return (norm > 0f) ? pi : -pi;
        }

        public static bool IsTurnAhead(IReadOnlyList<GridPoint> path, int index)
        {
            // 判定指定路径节点处是否需要改变行进方向。
            // index: 当前节点在路径中的索引。
            if (index <= 0 || index >= path.Count - 1) return false;
            int dx1 = path[index].X - path[index - 1].X;
            int dy1 = path[index].Y - path[index - 1].Y;
            int dx2 = path[index + 1].X - path[index].X;
            int dy2 = path[index + 1].Y - path[index].Y;
            return dx1 != dx2 || dy1 != dy2;
        }

        private static (float X, float Y) GetGridCenterPhysical(GridPoint grid, float cellSizeMeters)
        {
            // 获取网格中心的二维世界物理坐标。
            return ((grid.X + 0.5f) * cellSizeMeters, (grid.Y + 0.5f) * cellSizeMeters);
        }

        private static (float Dist, float ProjRemaining, float Dx, float Dy, int SegDx, int SegDy) CalculateTargetMetrics(
            SimulatedRobot robot,
            GridPoint targetGrid,
            GridPoint prevGrid,
            float cellSizeMeters)
        {
            // 计算小车到目标网格中心的物理几何向量、欧氏距离与沿航段的投影剩余距离。
            var (targetPhysX, targetPhysY) = GetGridCenterPhysical(targetGrid, cellSizeMeters);
            float dx = targetPhysX - robot.Position.X;
            float dy = targetPhysY - robot.Position.Y;
            float dist = (float)Math.Sqrt(dx * dx + dy * dy);

            int segDx = targetGrid.X - prevGrid.X;
            int segDy = targetGrid.Y - prevGrid.Y;
            float segLen = (float)Math.Sqrt(segDx * segDx + segDy * segDy);
            float projRemaining = (segLen > 1e-4f) ? (dx * segDx + dy * segDy) / segLen : dist;

            return (dist, projRemaining, dx, dy, segDx, segDy);
        }

        private float CalculateRemainingStraightDistance(SimulatedRobot robot, float cellSizeMeters)
        {
            // 计算沿当前正交直道延伸到转弯点或授权终点的带符号正向投影剩余距离。
            // robot: 控制目标机器人实体; cellSizeMeters: 单栅格物理尺寸。
            if (CurrentPath == null || CurrentTargetIndex >= CurrentPath.Count) return 0f;

            int endIdx = CurrentTargetIndex;
            while (endIdx < CurrentPath.Count - 1 && endIdx < AuthorizedIndex)
            {
                if (IsTurnAhead(CurrentPath, endIdx))
                {
                    break;
                }
                endIdx++;
            }

            var (endPhysX, endPhysY) = GetGridCenterPhysical(CurrentPath[endIdx], cellSizeMeters);
            GridPoint prevGrid = CurrentTargetIndex > 0 ? CurrentPath[CurrentTargetIndex - 1] : CurrentPath[CurrentTargetIndex];
            GridPoint targetGrid = CurrentPath[CurrentTargetIndex];
            int segDx = targetGrid.X - prevGrid.X;
            int segDy = targetGrid.Y - prevGrid.Y;

            if (segDx != 0 || segDy != 0)
            {
                float dirLen = (float)Math.Sqrt(segDx * segDx + segDy * segDy);
                float dirX = segDx / dirLen;
                float dirY = segDy / dirLen;
                float proj = (endPhysX - robot.Position.X) * dirX + (endPhysY - robot.Position.Y) * dirY;
                return Math.Max(0f, proj);
            }

            // 第 0 步就近归正段：计算到目标锚点几何中心的实际距离
            return robot.Position.DistanceTo(endPhysX, endPhysY);
        }

        public RobotCommand ComputeNextCommand(SimulatedRobot robot, float cellSizeMeters, float dt)
        {
            // 计算当前仿真步长下应下发给机器人的基础控制指令。
            // robot: 控制目标机器人体。
            if (robot == null || !HasPath || IsPathCompleted)
            {
                return RobotCommand.Stop;
            }

            // 1. 检查授权是否限制前进
            if (CurrentTargetIndex > AuthorizedIndex)
            {
                // 当前目标尚未获得交通预约授权，机器人必须减速并在上一网格中心平稳停靠等待
                IsAwaitingAuthorization = true;
                return RobotCommand.Stop;
            }

            IsAwaitingAuthorization = false;
            GridPoint targetGrid = CurrentPath[CurrentTargetIndex];
            GridPoint prevGrid = CurrentTargetIndex > 0 ? CurrentPath[CurrentTargetIndex - 1] : targetGrid;
            var (dist, projRemaining, dx, dy, segDx, segDy) = CalculateTargetMetrics(robot, targetGrid, prevGrid, cellSizeMeters);

            bool isFinalNode = (CurrentTargetIndex == CurrentPath.Count - 1);
            bool isAuthorizedSegmentEnd = (CurrentTargetIndex == AuthorizedIndex);
            bool isNextTurn = (CurrentTargetIndex > 0 && CurrentTargetIndex < CurrentPath.Count - 1) &&
                              IsTurnAhead(CurrentPath, CurrentTargetIndex);
            bool isHomeDocking = (CurrentTargetIndex == 0);
            bool isFlyByNode = !isFinalNode && !isAuthorizedSegmentEnd && !isNextTurn && !isHomeDocking;

            // 2. 检查是否到达当前节点容差范围或穿过通过点
            bool isStopped = robot.LinearVelocity <= robot.Config.SpeedTolerance;
            if (isFinalNode)
            {
                // 到达最终目标点：由 PID 闭环稳定收敛至中心精细容差内停稳宣告完成
                if (dist <= 0.012f || projRemaining <= 0.003f)
                {
                    if (isStopped)
                    {
                        IsPathCompleted = true;
                        _dockingPid.Reset();
                        return RobotCommand.Stop;
                    }
                    return RobotCommand.Stop;
                }
            }
            else if (isAuthorizedSegmentEnd || isNextTurn || isHomeDocking)
            {
                // 授权终点、前方拐弯或就近归正锚点：
                // 1. 未越过中心时 (projRemaining > 0)：严格由 PID 闭环稳定收敛至中心 1mm 以内抱闸，保证拐角横向偏差严格在 1mm 以内
                // 2. 停稳后已微过冲越过中心时 (projRemaining <= 0)：非归正段宽容放行推进节点，杜绝站桩死锁
                bool isAlignedAhead = (projRemaining <= 0.001f && dist <= 0.002f) || (dist <= 0.001f);
                bool isOvershotWhenStopped = !isHomeDocking && isStopped && projRemaining <= 0.001f && dist <= 0.025f;
                bool isAuthEndDocked = isAuthorizedSegmentEnd && isStopped && dist <= 0.020f;
                bool isAuthExtendedDocked = !isAuthorizedSegmentEnd && (CurrentTargetIndex < AuthorizedIndex) && !isNextTurn && isStopped && dist <= 0.020f;

                bool isDocked = isAlignedAhead || isOvershotWhenStopped || isAuthEndDocked || isAuthExtendedDocked;
                if (isDocked)
                {
                    if (isStopped)
                    {
                        _dockingPid.Reset();

                        // 归正锚点 (第0格) 对齐停稳后，无条件切换至第 1 个航段目标节点
                        if (isHomeDocking)
                        {
                            CurrentTargetIndex++;
                            if (CurrentTargetIndex >= CurrentPath.Count)
                            {
                                IsPathCompleted = true;
                                return RobotCommand.Stop;
                            }
                            if (CurrentTargetIndex > AuthorizedIndex)
                            {
                                IsAwaitingAuthorization = true;
                                return RobotCommand.Stop;
                            }
                        }
                        else if (isAuthorizedSegmentEnd)
                        {
                            // 真正处于授权终点且前方尚未取得新授权：保持在当前中心抱闸等待
                            IsAwaitingAuthorization = true;
                            return RobotCommand.Stop;
                        }
                        else
                        {
                            // 转向点停稳或授权已更新解禁：安全推进至下一节点继续行进
                            CurrentTargetIndex++;
                            if (CurrentTargetIndex >= CurrentPath.Count)
                            {
                                IsPathCompleted = true;
                                return RobotCommand.Stop;
                            }
                            if (CurrentTargetIndex > AuthorizedIndex)
                            {
                                IsAwaitingAuthorization = true;
                                return RobotCommand.Stop;
                            }
                        }
                    }
                    else
                    {
                        return RobotCommand.Stop;
                    }
                }
            }
            else
            {
                // 直道中间飞掠通过点 (Fly-by)：不减速连续巡航，一旦进入容差或越过中心立即切换到下一节点
                if (dist <= robot.Config.PositionTolerance || projRemaining <= 0.05f)
                {
                    CurrentTargetIndex++;
                    if (CurrentTargetIndex >= CurrentPath.Count)
                    {
                        IsPathCompleted = true;
                        return RobotCommand.Stop;
                    }

                    // 核心刚性闭塞门禁：自增至新目标节点后必须当场核验新节点授权！未获准通行坚决禁止无票冒进，立即在当前网格停靠等待
                    if (CurrentTargetIndex > AuthorizedIndex)
                    {
                        IsAwaitingAuthorization = true;
                        return RobotCommand.Stop;
                    }
                }
            }

            // 重新计算向当前有效节点的矢量
            targetGrid = CurrentPath[CurrentTargetIndex];
            prevGrid = CurrentTargetIndex > 0 ? CurrentPath[CurrentTargetIndex - 1] : targetGrid;
            (dist, projRemaining, dx, dy, segDx, segDy) = CalculateTargetMetrics(robot, targetGrid, prevGrid, cellSizeMeters);

            isFinalNode = (CurrentTargetIndex == CurrentPath.Count - 1);
            isAuthorizedSegmentEnd = (CurrentTargetIndex == AuthorizedIndex);
            isNextTurn = (CurrentTargetIndex > 0 && CurrentTargetIndex < CurrentPath.Count - 1) &&
                         IsTurnAhead(CurrentPath, CurrentTargetIndex);
            isHomeDocking = (CurrentTargetIndex == 0);
            isFlyByNode = !isFinalNode && !isAuthorizedSegmentEnd && !isNextTurn && !isHomeDocking;

            // 3. 航向对齐判断：归正微运动段朝向锚点中心，常规航段使用严格正交航向锁定
            float desiredHeading = (segDx != 0 || segDy != 0)
                ? SnapToOrthogonalHeading((float)Math.Atan2(segDy, segDx))
                : (float)Math.Atan2(dy, dx);

            float angleDiff = Pose2D.AngleDifference(desiredHeading, robot.Position.Heading);

            if (Math.Abs(angleDiff) > robot.Config.HeadingTolerance)
            {
                // 若带有线速度，先彻底制动停稳在中心，再执行原地自旋
                if (robot.LinearVelocity > robot.Config.SpeedTolerance)
                {
                    return RobotCommand.Stop;
                }

                _isTurningAtCorner = true;
                // 下发转向 (角度) 信号
                return RobotCommand.Rotate(angleDiff);
            }

            // 航向已对齐：检查是否刚刚从自旋状态中彻底停稳结束，若是则触发转向完成标志
            if (_isTurningAtCorner && Math.Abs(robot.AngularVelocity) <= 0.05f)
            {
                _isTurningAtCorner = false;
                _justCompletedTurn = true;
            }

            // 4. 到站或转弯前动力学减速与闭环 PID 精准对位判断
            bool requiresBrakingToStop = isFinalNode || isAuthorizedSegmentEnd || isNextTurn || isHomeDocking;
            bool isBrakingForAuthEnd = false;

            // 动力学提前制动前瞻：计算以当前速度滑行至当前连续正交直道终点 (第一个转弯点或授权终点) 所需的物理制动滑行距离
            // 严格以直道终点作为刹车前瞻目标并适度提前 0.1m 启动阶梯降速，确保小车在到达转弯点前已降至低速微调区间
            float straightRemainingDist = CalculateRemainingStraightDistance(robot, cellSizeMeters);
            float stoppingDistance = (robot.LinearVelocity * robot.LinearVelocity) / (2f * robot.Config.LinearDeceleration);
            float dynamicBrakingMargin = Math.Max(0.42f, cellSizeMeters * 0.6f + 0.10f);

            if (straightRemainingDist <= stoppingDistance + dynamicBrakingMargin)
            {
                requiresBrakingToStop = true;
                isBrakingForAuthEnd = true;
            }

            if (requiresBrakingToStop)
            {
                // 仅当当前节点即为停车对齐目标且物理线速度已降为低速时，才启动闭环微调 (距离中心 0.15m 启动 PID 控制)
                bool isAtBrakingTarget = isFinalNode || isAuthorizedSegmentEnd || isNextTurn || isHomeDocking;
                float creepThreshold = Math.Max(robot.Config.CreepThreshold, 0.15f);

                if (isAtBrakingTarget && projRemaining <= creepThreshold && robot.LinearVelocity <= 0.40f)
                {
                    if (projRemaining <= 0.001f)
                    {
                        // 极度接近网格几何中心，彻底抱闸停稳
                        return RobotCommand.Stop;
                    }

                    // 闭环 PID 动态微调爬行速度并映射为单步平滑微调位移 (最大爬行限速与 0.40m/s 入口速度对齐平滑过渡)
                    _dockingPid.Kp = Math.Max(robot.Config.AlignmentKp, 3.0f);
                    _dockingPid.Kd = robot.Config.AlignmentKd;
                    _dockingPid.MaxOutput = Math.Max(robot.Config.CreepMaxSpeed, 0.40f);
                    _dockingPid.MinOutput = 0f;

                    float targetSpeed = _dockingPid.Compute(projRemaining, dt);
                    float maxStep = Math.Max(0.001f, projRemaining);
                    float stepMove = Math.Clamp(targetSpeed * dt, 0.001f, maxStep);
                    return RobotCommand.Move(stepMove);
                }

                // 在高速减速阶段：将梯形减速终点从栅格中心修改为距离栅格中心 0.1m 的位置
                // 即使小车计算的停止位置位于 PID 控制阈值 (0.15m) 与栅格中心 (0.0m) 之间，避免小车速度过大超过 PID 范围发生过冲
                float rawRemaining = isBrakingForAuthEnd ? straightRemainingDist : projRemaining;
                float effectiveBrakingDist = Math.Max(0f, rawRemaining - 0.10f);

                if (effectiveBrakingDist <= 0.003f)
                {
                    // 已进入距离栅格中心 0.1m 以内的区间，梯形减速已达到其目标终点，下发制动信号让小车迅速降速交由 PID 闭环控制
                    return RobotCommand.Stop;
                }
                return RobotCommand.Move(effectiveBrakingDist);
            }

            // 5. 直道连续全速巡航：下发延伸到拐弯点或终点的累积距离，避免小车每格误判减速
            float moveDistance = isFlyByNode
                ? Math.Max(dist, CalculateRemainingStraightDistance(robot, cellSizeMeters))
                : dist;

            return RobotCommand.Move(moveDistance);
        }
    }
}
