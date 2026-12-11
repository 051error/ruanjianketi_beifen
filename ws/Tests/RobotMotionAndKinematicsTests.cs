using System;
using System.Collections.Generic;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Motion;
using WarehouseGridSimulation.Core.Robots;

namespace WarehouseGridSimulation.Tests
{
    [TestClass]
    public class RobotMotionAndKinematicsTests
    {
        [TestMethod]
        public void PoseInterpolation_UsesShortestAngleAndClampsEndpoints()
        {
            // 验证位姿插值跨越角度边界并限制插值范围。
            // from: 起始位姿；to: 终止位姿；middle: 插值中点位姿；reverse: 反向插值位姿。
            var from = new Pose2D(1f, 2f, 170f * (float)Math.PI / 180f);
            var to = new Pose2D(3f, 6f, -170f * (float)Math.PI / 180f);

            var middle = Pose2D.Lerp(from, to, 0.5f);
            Assert.AreEqual(2f, middle.X, 1e-5f);
            Assert.AreEqual(4f, middle.Y, 1e-5f);
            Assert.AreEqual((float)Math.PI, Math.Abs(middle.Heading), 1e-5f);
            Assert.AreEqual(from, Pose2D.Lerp(from, to, -1f));
            Assert.AreEqual(to, Pose2D.Lerp(from, to, 2f));

            var reverse = Pose2D.Lerp(to, from, 0.5f);
            Assert.AreEqual((float)Math.PI, Math.Abs(reverse.Heading), 1e-5f);
        }

        [TestMethod]
        public void Snapshot_PreviousPositionTracksStepsAndResetWithoutMutatingPublishedSnapshots()
        {
            // 验证快照保留上一步位姿并在复位后立即同步。
            // engine: 仿真引擎实例；first: 第一步快照；firstRobot: 首个机器人快照；firstPosition: 初始位姿；firstPreviousPosition: 初始上一帧位姿；resetPose: 复位瞬移位姿。
            var map = new GridMap(10, 10, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { AutoPauseOnCollision = false });
            var robot = new SimulatedRobot(1, new GridPoint(1, 1), 0f, map.CellSizeMeters);
            engine.AddRobot(robot);
            robot.ExecuteCommand(RobotCommand.Move(1f));
            engine.Start();

            var first = engine.Step();
            var firstRobot = first.Robots[0];
            var firstPosition = firstRobot.Position;
            var firstPreviousPosition = firstRobot.PreviousPosition;
            Assert.AreEqual(robot.PreviousPosition, firstRobot.PreviousPosition);
            Assert.IsTrue(firstRobot.Position.X > firstRobot.PreviousPosition.X);

            var second = engine.Step();
            Assert.AreEqual(firstPosition, second.Robots[0].PreviousPosition);
            Assert.AreEqual(firstPreviousPosition, first.Robots[0].PreviousPosition);

            var resetPose = new Pose2D(2f, 2f, 1f);
            robot.TeleportForReset(resetPose);
            var reset = engine.PublishSnapshot();
            Assert.AreEqual(resetPose, reset.Robots[0].Position);
            Assert.AreEqual(resetPose, reset.Robots[0].PreviousPosition);
            Assert.AreEqual(firstPosition, first.Robots[0].Position);
        }

        [TestMethod]
        public void Scenario6_RobotStopsAtTargetWithinTolerance()
        {
            // 验证机器人沿路径运行并在目标点容差范围内精确停止。
            // controller: 运动控制器实例；path: 网格路径列表；targetPhysX: 目标物理中心X；targetPhysY: 目标物理中心Y；dist: 实际停靠位置距中心距离。
            float cellSize = 0.55f;
            var robot = new SimulatedRobot(1, new GridPoint(0, 0), 0f, cellSize);
            var controller = new MotionController(1);

            var path = new List<GridPoint> { new GridPoint(0, 0), new GridPoint(1, 0) };
            controller.SetPath(path, initialAuthorizedIndex: 1);

            float dt = 0.05f;
            int maxSteps = 150;

            for (int i = 0; i < maxSteps && !controller.IsPathCompleted; i++)
            {
                var cmd = controller.ComputeNextCommand(robot, cellSize, dt);
                robot.ExecuteCommand(cmd);
                robot.Step(dt, cellSize);
            }

            Assert.IsTrue(controller.IsPathCompleted, "运动控制器应判定路径到达完成");

            float targetPhysX = (1 + 0.5f) * cellSize;
            float targetPhysY = (0 + 0.5f) * cellSize;
            float dist = robot.Position.DistanceTo(targetPhysX, targetPhysY);

            Assert.IsTrue(dist <= robot.Config.PositionTolerance, $"停靠位置误差 {dist:F3}m 超出容差 {robot.Config.PositionTolerance:F3}m");
            Assert.IsTrue(robot.LinearVelocity <= robot.Config.SpeedTolerance, $"停靠后线速度 {robot.LinearVelocity:F3}m/s 超出容差");
        }

        [TestMethod]
        public void Scenario11_KinematicsParametersAndCenterGridPerception()
        {
            // 验证机器人动力学配置参数与网格中心读码感知约束。
            // robotMover: 移动测试机器人；center1X: 目标中心物理横坐标；distToCenter1: 距离网格中心距离。
            float cellSize = 0.55f;
            var robot = new SimulatedRobot(1, new GridPoint(0, 0), 0f, cellSize);

            Assert.AreEqual(1.5f, robot.Config.MaxLinearSpeed, 1e-4);
            Assert.AreEqual(1.5f, robot.Config.LinearAcceleration, 1e-4);
            Assert.AreEqual((float)Math.PI, robot.Config.TurnSpeed, 1e-4);
            Assert.AreEqual(2f * (float)Math.PI, robot.Config.AngularAcceleration, 1e-4);

            robot.ExecuteCommand(RobotCommand.TurnRight);
            robot.Step(0.1f, cellSize);
            Assert.IsTrue(robot.AngularVelocity > 0f);
            Assert.IsTrue(robot.AngularVelocity < robot.Config.TurnSpeed, "角速度应随角加速度平滑累加，不可瞬间突变");

            var robotMover = new SimulatedRobot(2, new GridPoint(0, 0), 0f, cellSize);
            Assert.AreEqual(new GridPoint(0, 0), robotMover.GridPosition);

            robotMover.ExecuteCommand(RobotCommand.MoveForward);
            for (int i = 0; i < 5; i++)
            {
                robotMover.Step(0.08f, cellSize);
            }

            float center1X = (1 + 0.5f) * cellSize;
            float distToCenter1 = Math.Abs(robotMover.Position.X - center1X);
            if (distToCenter1 > robotMover.Config.PositionTolerance)
            {
                Assert.AreEqual(new GridPoint(0, 0), robotMover.GridPosition, "未到达栅格正中央前不可判定为新栅格");
            }

            while (Math.Abs(robotMover.Position.X - center1X) > robotMover.Config.PositionTolerance && robotMover.Position.X < center1X)
            {
                robotMover.Step(0.01f, cellSize);
            }
            Assert.AreEqual(new GridPoint(1, 0), robotMover.GridPosition, "到达栅格正中央后方可识别并更新为当前栅格");
        }

        [TestMethod]
        public void Scenario22_StraightCruiseAndFinalOrthogonalHeadingAlignment()
        {
            // 验证机器人沿长直道连续平滑巡航到站，停稳后朝向精确对齐正交四方向之一。
            // headingDiff: 最终航向与正向角度偏差。
            var app = new SimulationApp();
            var target = new GridPoint(15, 21);

            var res = app.NavigateRobot(1, target);
            Assert.IsTrue(res.Success);

            app.RunHeadless(60);

            var robot = app.Engine.GetRobot(1);
            var mc = app.Engine.GetMotionController(1);

            Assert.IsTrue(mc.IsPathCompleted, "长直道巡航应平滑完成到达");
            Assert.AreEqual(target, robot.ConfirmedGrid, "机器人应精确停靠在目标栅格中央");
            Assert.IsTrue(robot.LinearVelocity <= robot.Config.SpeedTolerance, "停靠后线速度应完全降为 0");

            float expectedHeading = -(float)Math.PI * 0.5f;
            float headingDiff = Math.Abs(Pose2D.AngleDifference(expectedHeading, robot.Position.Heading));
            Assert.IsTrue(headingDiff < 0.05f, $"到达终点后朝向必须严格对齐正交正向 (向上 -90°)，当前偏角: {robot.Position.Heading * 180f / Math.PI:F1}°");
        }

        [TestMethod]
        public void Scenario24_MovementStrictlyPassesThroughGridCentersAndMatchesTrack()
        {
            // 验证机器人在沿航段移动时横向偏离中心线误差严格受控于一毫米之内。
            // maxCrossTrackError: 行驶过程中的最大横向轨迹偏差；expectedCenterX: 航道标准中心横坐标。
            var app = new SimulationApp();
            float cellSize = app.CurrentMap.CellSizeMeters;
            var target = new GridPoint(15, 22);

            app.NavigateRobot(1, target);

            float maxCrossTrackError = 0f;
            float expectedCenterX = (15 + 0.5f) * cellSize;

            for (int i = 0; i < 40; i++)
            {
                app.Engine.Step();
                var r = app.Engine.GetRobot(1);
                if (r.LinearVelocity > 0.1f)
                {
                    float crossError = Math.Abs(r.Position.X - expectedCenterX);
                    if (crossError > maxCrossTrackError)
                    {
                        maxCrossTrackError = crossError;
                    }
                }
            }

            Assert.IsTrue(maxCrossTrackError < 1e-4f, $"小车在行驶过程中横向轨迹最大偏差为 {maxCrossTrackError:F5}m，必须严格对齐蓝色规划中心线");
        }

        [TestMethod]
        public void Scenario25_RobotRotationFollowsTrapezoidalDecelerationProfile()
        {
            // 验证机器人在原地转向时角速度按角加速度平滑加速并按角减速度梯形减速到位。
            // maxObservedOmega: 转向过程中观测到的最大角速度峰值；lastOmegaBeforeStop: 停稳到位前最后一个步长记录的角速度；sawDeceleration: 减速过程观察标志。
            var robot = new SimulatedRobot(1, new GridPoint(5, 5), 0f, 0.55f);
            float targetAngle = (float)Math.PI * 0.5f;
            robot.ExecuteCommand(RobotCommand.Rotate(targetAngle));

            float dt = 0.05f;
            float maxObservedOmega = 0f;
            float lastOmegaBeforeStop = 0f;
            bool sawDeceleration = false;

            for (int i = 0; i < 50 && robot.RemainingAngle > 0f; i++)
            {
                float prevOmega = Math.Abs(robot.AngularVelocity);
                robot.Step(dt, 0.55f);
                float curOmega = Math.Abs(robot.AngularVelocity);

                if (curOmega > maxObservedOmega)
                {
                    maxObservedOmega = curOmega;
                }

                if (prevOmega > 0.5f && curOmega < prevOmega && robot.RemainingAngle > 0f)
                {
                    sawDeceleration = true;
                }

                if (robot.RemainingAngle > 0f)
                {
                    lastOmegaBeforeStop = curOmega;
                }
            }

            Assert.IsTrue(maxObservedOmega > 0.5f, "转向过程中应加速至有效角速度");
            Assert.IsTrue(sawDeceleration, "转向到位前必须观测到按角减速度逐步减速的平滑制动过程");
            Assert.IsTrue(lastOmegaBeforeStop < maxObservedOmega, "到位前最后一个步长的角速度应显著低于峰值角速度，杜绝高速瞬间归零");
            Assert.AreEqual(0f, robot.RemainingAngle, 1e-4f, "目标旋转角度应精确完成");
        }

        [TestMethod]
        public void Scenario26_PidClosedLoopArrivalWithoutCoordinateTeleport()
        {
            // 验证机器人在运动控制器闭环 PID 驱动下平滑到站，全程无坐标跳变。
            // prevPos: 前一仿真步长的世界坐标；maxStepJump: 记录的最大单步位移跳变距离。
            var app = new SimulationApp();
            var target = new GridPoint(15, 24);

            var navRes = app.NavigateRobot(1, target);
            Assert.IsTrue(navRes.Success);

            var r = app.Engine.GetRobot(1);
            var prevPos = r.Position;
            float maxStepJump = 0f;

            for (int i = 0; i < 50; i++)
            {
                app.Engine.Step();
                float stepDist = r.Position.DistanceTo(prevPos.X, prevPos.Y);
                if (stepDist > maxStepJump)
                {
                    maxStepJump = stepDist;
                }
                prevPos = r.Position;
            }

            var mc = app.Engine.GetMotionController(1);
            Assert.IsTrue(mc.IsPathCompleted, "小车应通过 PID 闭环平滑停稳到站");
            Assert.AreEqual(target, r.ConfirmedGrid, "地标中心应成功确认目标栅格");
            Assert.IsTrue(maxStepJump <= 0.16f, $"最大单步位移为 {maxStepJump:F3}m，严禁出现瞬移坐标跳变");
        }

        [TestMethod]
        public void Scenario29_LateralCrossTrackPidDynamicallyEliminatesTrackingOffset()
        {
            // 验证机器人在完成拐弯转向切入新航道后高精度伺服自旋到位并消除横向偏移。
            // cornerTarget: 包含直角拐弯的目标网格；expectedX: 拐弯后垂直航道标准中心横坐标。
            var app = new SimulationApp();
            var cornerTarget = new GridPoint(19, 23);

            var navRes = app.NavigateRobot(1, cornerTarget);
            Assert.IsTrue(navRes.Success);

            var r = app.Engine.GetRobot(1);
            float cellSize = app.CurrentMap.CellSizeMeters;
            float expectedX = (19 + 0.5f) * cellSize;
            float maxCrossTrackError = 0f;

            for (int i = 0; i < 90; i++)
            {
                app.Engine.Step();

                if (r.Position.Y < (26 + 0.5f) * cellSize && r.LinearVelocity > 0.1f)
                {
                    float lateralError = Math.Abs(r.Position.X - expectedX);
                    if (lateralError > maxCrossTrackError)
                    {
                        maxCrossTrackError = lateralError;
                    }
                }
            }

            var mc = app.Engine.GetMotionController(1);
            Assert.IsTrue(mc.IsPathCompleted, "折线导航应顺利完成到达");
            Assert.AreEqual(cornerTarget, r.ConfirmedGrid, "最终地标应精准匹配目标点");
            Assert.IsTrue(maxCrossTrackError < 0.001f,
                $"新航道巡航最大横向偏差为 {maxCrossTrackError:F5}m，应严格收敛至 1mm 以内");
        }

        [TestMethod]
        public void Scenario47_KinematicBrakingIsStrictlyMonotonicWithoutSpeedBounce()
        {
            // 验证小车在制动减速全流程中线速度严格单调递减直至平稳停稳。
            // prevSpeed: 上一帧速度；hasStartedDecelerating: 是否已开启减速。
            var robot = new SimulatedRobot(1, new GridPoint(0, 0), 0f, 0.55f);

            robot.ExecuteCommand(RobotCommand.Move(5.0f));
            float dt = 0.1f;
            for (int i = 0; i < 10; i++)
            {
                robot.Step(dt, 0.55f);
            }

            Assert.IsTrue(robot.LinearVelocity >= 1.0f, "小车应已加速至巡航高速度");

            robot.ExecuteCommand(RobotCommand.Move(0.1f));

            float prevSpeed = robot.LinearVelocity;
            bool hasStartedDecelerating = false;

            for (int i = 0; i < 20; i++)
            {
                robot.Step(dt, 0.55f);
                float curSpeed = robot.LinearVelocity;

                if (curSpeed < prevSpeed)
                {
                    hasStartedDecelerating = true;
                }

                if (hasStartedDecelerating)
                {
                    Assert.IsTrue(curSpeed <= prevSpeed + 1e-4f, $"小车一旦进入减速阶段速度绝不可反弹上升 (当前速度 {curSpeed:F3} > 前一帧速度 {prevSpeed:F3})");
                }

                prevSpeed = curSpeed;
                if (curSpeed == 0f) break;
            }

            Assert.IsTrue(hasStartedDecelerating, "小车必须经历减速过程");
            Assert.AreEqual(0f, robot.LinearVelocity, 1e-3f, "小车必须最终平稳停稳");
        }
    }
}
