using System;
using System.Collections.Generic;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using WarehouseGridSimulation.Core.Collision;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Motion;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Traffic;

namespace WarehouseGridSimulation.Tests
{
    [TestClass]
    public class TrafficAndCollisionTests
    {
        [TestMethod]
        public void Scenario4_TwoRobotsCannotEnterSameGrid()
        {
            // 验证两车不能同时预约或进入同一网格。
            // manager: 交通预约管理器；targetGrid: 目标冲突网格；r1Allowed: 1号车授权申请结果；r2Allowed: 2号车授权申请结果；reason1: 1号车授权错误原因；reason2: 2号车授权错误原因。
            var manager = new GridReservationManager();
            var targetGrid = new GridPoint(5, 5);

            manager.RegisterRobotInitialGrid(1, new GridPoint(4, 5));
            manager.RegisterRobotInitialGrid(2, new GridPoint(6, 5));

            bool r1Allowed = manager.TryAcquireStepAuthorization(1, new GridPoint(4, 5), targetGrid, out string reason1);
            Assert.IsTrue(r1Allowed);
            Assert.IsNull(reason1);

            bool r2Allowed = manager.TryAcquireStepAuthorization(2, new GridPoint(6, 5), targetGrid, out string reason2);
            Assert.IsFalse(r2Allowed);
            Assert.IsNotNull(reason2);
            Assert.IsTrue(reason2.Contains("优先预约") || reason2.Contains("占用"));
        }

        [TestMethod]
        public void Scenario5_TwoRobotsCannotCrossSameEdgeOpposite()
        {
            // 验证两车不能在同一条拓扑边上对向穿行。
            // gridA: 边端点A；gridB: 边端点B；gridC: 机器人2初始点；r1Fail: 1号车授权失败信息；reason: 2号车对向通行拒绝原因。
            var manager = new GridReservationManager();
            var gridA = new GridPoint(3, 3);
            var gridB = new GridPoint(4, 3);
            var gridC = new GridPoint(5, 3);

            manager.RegisterRobotInitialGrid(1, gridA);
            manager.RegisterRobotInitialGrid(2, gridC);

            bool r1Allowed = manager.TryAcquireStepAuthorization(1, gridA, gridB, out string r1Fail);
            Assert.IsTrue(r1Allowed, $"R1 应成功获得通行授权: {r1Fail}");

            bool r2Allowed = manager.TryAcquireStepAuthorization(2, gridB, gridA, out string reason);
            Assert.IsFalse(r2Allowed, "对向申请同一条边应被绝对拒绝");
            Assert.IsNotNull(reason);
            Assert.IsTrue(reason.Contains("对向通行") || reason.Contains("占用"));
        }

        [TestMethod]
        public void Scenario9_IndependentCollisionDetector_DetectsCollision()
        {
            // 验证独立碰撞检测器能精准发现车身包络干涉碰撞场景。
            // detector: 独立碰撞检测器实例；robotA: 处于碰撞位姿的A车；robotB: 处于碰撞位姿的B车；collisions: 检测出的碰撞事件列表。
            var detector = new CollisionDetector();
            var map = new GridMap(10, 10, 0.55f);

            var robotA = new SimulatedRobot(1, 2.0f, 2.0f, 0f, 0.55f);
            var robotB = new SimulatedRobot(2, 2.2f, 2.0f, (float)Math.PI, 0.55f);

            var collisions = detector.CheckCollisions(1.0f, new[] { robotA, robotB }, map);

            Assert.IsTrue(collisions.Count > 0, "独立碰撞检测器应成功发现车身重叠碰撞");
            Assert.AreEqual(CollisionType.RobotWithRobot, collisions[0].Type);
            Assert.AreEqual(1, collisions[0].RobotId1);
            Assert.AreEqual(2, collisions[0].RobotId2);
        }

        [TestMethod]
        public void Scenario12_SignalTypesAndContinuousMotionWithMutualExclusion()
        {
            // 验证前进位移与原地转向控制信号的执行及动作互斥约束。
            // startCenterX: 初始物理中心X坐标；movedDist: 实际直线移动位移。
            float cellSize = 0.55f;
            var robot = new SimulatedRobot(1, new GridPoint(5, 5), 0f, cellSize);

            robot.ExecuteCommand(RobotCommand.Move(1.10f));
            for (int i = 0; i < 40; i++)
            {
                robot.Step(0.05f, cellSize);
            }
            Assert.AreEqual(0f, robot.LinearVelocity, 1e-4, "定量位移执行完毕后应自动减速制动停稳");
            float startCenterX = (5 + 0.5f) * cellSize;
            float movedDist = robot.Position.X - startCenterX;
            Assert.AreEqual(1.10f, movedDist, 0.05f, "前进距离应精确匹配设定位移参数");

            robot.ExecuteCommand(RobotCommand.Rotate((float)Math.PI * 0.5f));
            for (int i = 0; i < 40; i++)
            {
                robot.Step(0.05f, cellSize);
            }
            Assert.AreEqual(0f, robot.AngularVelocity, 1e-4, "定量旋转执行完毕后角速度应归零停稳");
            Assert.AreEqual((float)Math.PI * 0.5f, robot.Position.Heading, 0.05f, "最终航向应匹配设定旋转角度");

            robot.ExecuteCommand(RobotCommand.Move(10f));
            robot.Step(0.1f, cellSize);
            Assert.IsTrue(robot.LinearVelocity > 0.1f, "机器人正在前进加速");
            robot.ExecuteCommand(RobotCommand.Rotate((float)Math.PI * 0.5f));
            Assert.AreEqual(0f, robot.RemainingAngle, "前进运动中下发转向角度应被严格拒绝，剩余旋转角为 0");
            Assert.AreEqual(0f, robot.AngularVelocity, "前进运动中角速度应强制保持为 0");

            robot.ExecuteCommand(RobotCommand.Stop);
            while (robot.LinearVelocity > 0f)
            {
                robot.Step(0.05f, cellSize);
            }
            Assert.AreEqual(0f, robot.LinearVelocity, "停止制动后线速度应完全降为 0");

            robot.ExecuteCommand(RobotCommand.Rotate((float)Math.PI * 0.5f));
            robot.Step(0.1f, cellSize);
            Assert.IsTrue(Math.Abs(robot.AngularVelocity) > 0.1f, "机器人正在原地旋转");
            robot.ExecuteCommand(RobotCommand.Move(5f));
            Assert.AreEqual(0f, robot.RemainingDistance, "原地旋转中下发前进位移应被严格拒绝，剩余位移为 0");
            Assert.AreEqual(0f, robot.LinearVelocity, "原地旋转中线速度应强制保持为 0");
        }

        [TestMethod]
        public void Scenario19_HoverBetweenGridsMaintainsDoubleLock()
        {
            // 验证机器人在两格之间行驶未扫到新地标时维持双格占用锁与通道边锁。
            // startGrid: 初始所处栅格；nextGrid: 前往目标栅格；followerGrid: 后方拟驶入机器人所在栅格；r1Authorized: 1号车授权申请结果；rejectReason: 拒绝授权原因。
            var manager = new GridReservationManager();
            var startGrid = new GridPoint(2, 2);
            var nextGrid = new GridPoint(3, 2);
            var followerGrid = new GridPoint(1, 2);

            manager.RegisterRobotInitialGrid(1, startGrid);
            manager.RegisterRobotInitialGrid(2, followerGrid);

            bool r1Authorized = manager.TryAcquireStepAuthorization(1, startGrid, nextGrid, out _);
            Assert.IsTrue(r1Authorized);

            manager.UpdateOccupancyAndRelease(1, startGrid, nextGrid, startGrid);

            Assert.IsTrue(manager.OccupiedGrids.ContainsKey(startGrid), "原栅格必须保持被机器人 1 占用");
            Assert.IsTrue(manager.ReservedGrids.ContainsKey(nextGrid), "目标栅格必须保持被机器人 1 预约");

            bool r2Allowed = manager.TryAcquireStepAuthorization(2, followerGrid, startGrid, out string rejectReason);
            Assert.IsFalse(r2Allowed, "后方小车不得驶入前车尚未扫码交接的原栅格");
            Assert.IsTrue(rejectReason.Contains("占用"));
        }

        [TestMethod]
        public void Scenario33_DynamicBrakingLookaheadReservationAndSafetyStop()
        {
            // 验证基于动力学制动距离加安全冗余的 3 格前瞻移动闭塞锁定机制保证对向停稳零碰撞。
            // engine: 仿真引擎实例；singleRobot: 单机测试机器人；navResult: 导航结果；singleMc: 单机运动控制器；r1: 对向测试1号机器人；r2: 对向测试2号机器人；p1: 1号车路径；p2: 2号车路径；mc1: 1号车控制器；mc2: 2号车控制器。
            var map = new GridMap(20, 20, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { LookaheadAuthorizationSteps = 3 });

            var singleRobot = new SimulatedRobot(1, new GridPoint(2, 2), 0f, 0.55f);
            engine.AddRobot(singleRobot);
            var navResult = engine.NavigateRobot(1, new GridPoint(8, 2));
            Assert.IsTrue(navResult.Success);

            for (int i = 0; i < 60; i++)
            {
                engine.Step();
            }

            var singleMc = engine.GetMotionController(1);
            Assert.IsTrue(singleMc.IsPathCompleted, "单机在 3 格滑动闭塞窗口下应顺利巡航到达终点");
            Assert.AreEqual(new GridPoint(8, 2), singleRobot.ConfirmedGrid);

            engine.Reset(map);
            engine.Config.AutoReplanningOnDeadlock = false;
            var r1 = new SimulatedRobot(1, new GridPoint(2, 5), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(8, 5), (float)Math.PI, 0.55f);
            engine.SetRobots(new[] { r1, r2 });

            var p1 = new List<GridPoint> { new GridPoint(2, 5), new GridPoint(3, 5), new GridPoint(4, 5), new GridPoint(5, 5), new GridPoint(6, 5), new GridPoint(7, 5), new GridPoint(8, 5) };
            var p2 = new List<GridPoint> { new GridPoint(8, 5), new GridPoint(7, 5), new GridPoint(6, 5), new GridPoint(5, 5), new GridPoint(4, 5), new GridPoint(3, 5), new GridPoint(2, 5) };

            var mc1 = engine.GetMotionController(1);
            var mc2 = engine.GetMotionController(2);
            mc1.SetPath(p1, initialAuthorizedIndex: 0);
            mc2.SetPath(p2, initialAuthorizedIndex: 0);

            engine.Start();

            for (int i = 0; i < 80; i++)
            {
                engine.Step();
            }

            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "对向移动闭塞锁定应杜绝任何实体碰撞事故");
            Assert.IsTrue(r1.Position.DistanceTo(r2.Position) >= 0.50f, "两台车应保持安全间距停稳且杜绝包络干涉碰撞");
            Assert.AreEqual(RobotMotionState.Stopped, r1.MotionState);
            Assert.AreEqual(RobotMotionState.Stopped, r2.MotionState);
        }

        [TestMethod]
        public void Scenario35_DeadlockDetectionAndAutonomousReplanningRecovery()
        {
            // 验证基于有向依赖图与 DFS 环路搜索的死锁检测精准度以及引擎自主在线重规划脱困机制。
            // deadlockMgr: 死锁管理器；resMgr: 资源预约管理器；bot1: 1号机器人；bot2: 2号机器人；controllers: 控制器映射字典；report: 死锁诊断报告；engMc1: 引擎1号控制器；engMc2: 引擎2号控制器。
            var map = new GridMap(15, 15, 0.55f);
            var deadlockMgr = new DeadlockManager { StallThresholdSeconds = 0.5, DeadlockConfirmationSeconds = 0.8 };
            var resMgr = new GridReservationManager();

            var bot1 = new SimulatedRobot(1, new GridPoint(3, 5), 0f, 0.55f);
            var bot2 = new SimulatedRobot(2, new GridPoint(4, 5), (float)Math.PI, 0.55f);
            resMgr.RegisterRobotInitialGrid(1, new GridPoint(3, 5));
            resMgr.RegisterRobotInitialGrid(2, new GridPoint(4, 5));

            var mc1 = new MotionController(1);
            var mc2 = new MotionController(2);
            mc1.SetPath(new[] { new GridPoint(3, 5), new GridPoint(4, 5), new GridPoint(5, 5) }, initialAuthorizedIndex: 0);
            mc2.SetPath(new[] { new GridPoint(4, 5), new GridPoint(3, 5), new GridPoint(2, 5) }, initialAuthorizedIndex: 0);

            var controllers = new Dictionary<int, MotionController> { [1] = mc1, [2] = mc2 };

            deadlockMgr.Diagnose(new[] { bot1, bot2 }, resMgr, map, 0.1f, id => controllers[id]);
            deadlockMgr.Diagnose(new[] { bot1, bot2 }, resMgr, map, 0.8f, id => controllers[id]);
            var report = deadlockMgr.Diagnose(new[] { bot1, bot2 }, resMgr, map, 1.8f, id => controllers[id]);

            Assert.AreEqual(DeadlockStatus.NeedGlobalReplanning, report.Status, "应成功识别两车对穿互相等待造成的死锁环");
            Assert.AreEqual(1, report.DeadlockCycles.Count);
            Assert.IsTrue(report.DeadlockCycles[0].Agents.Contains(1));
            Assert.IsTrue(report.DeadlockCycles[0].Agents.Contains(2));

            var engine = new SimulationEngine(map, new SimulationConfig { LookaheadAuthorizationSteps = 3 });
            engine.DeadlockManager.StallThresholdSeconds = 0.5;
            engine.DeadlockManager.DeadlockConfirmationSeconds = 0.8;

            var r1 = new SimulatedRobot(1, new GridPoint(3, 5), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(4, 5), (float)Math.PI, 0.55f);
            engine.SetRobots(new[] { r1, r2 });

            var engMc1 = engine.GetMotionController(1);
            var engMc2 = engine.GetMotionController(2);
            engMc1.SetPath(new[] { new GridPoint(3, 5), new GridPoint(4, 5), new GridPoint(5, 5) }, initialAuthorizedIndex: 0);
            engMc2.SetPath(new[] { new GridPoint(4, 5), new GridPoint(3, 5), new GridPoint(2, 5) }, initialAuthorizedIndex: 0);

            engine.Start();

            for (int i = 0; i < 30; i++)
            {
                engine.Step();
            }

            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "死锁自主消解全流程中绝不发生碰撞事故");
            Assert.IsTrue(engMc1.CurrentPath.Count > 0, "1 号车应成功获得重规划新路径");
            Assert.IsTrue(engMc2.CurrentPath.Count > 0, "2 号车应成功获得重规划新路径");
        }

        [TestMethod]
        public void Scenario36_StationaryBlockageDetectionAndAutonomousBypassReplanning()
        {
            // 验证在途机器人被已到站停泊车阻挡时识别静止阻挡并自主动态绕障重规划。
            var map = new GridMap(15, 15, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { LookaheadAuthorizationSteps = 3 });
            engine.DeadlockManager.StallThresholdSeconds = 0.3;
            engine.DeadlockManager.DeadlockConfirmationSeconds = 0.5;

            var r1 = new SimulatedRobot(1, new GridPoint(2, 5), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(5, 5), 0f, 0.55f);
            engine.SetRobots(new[] { r1, r2 });

            var mc1 = engine.GetMotionController(1);
            var mc2 = engine.GetMotionController(2);

            mc2.SetPath(new[] { new GridPoint(5, 5) }, initialAuthorizedIndex: 0);
            mc2.ClearPath();
            Assert.IsTrue(mc2.IsPathCompleted);

            mc1.SetPath(new[] { new GridPoint(2, 5), new GridPoint(3, 5), new GridPoint(4, 5), new GridPoint(5, 5), new GridPoint(6, 5), new GridPoint(7, 5) }, initialAuthorizedIndex: 0);

            engine.Start();

            for (int i = 0; i < 140; i++)
            {
                engine.Step();
            }

            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "全流程绝不与停泊车辆发生碰撞");
            Assert.AreEqual(new GridPoint(5, 5), r2.ConfirmedGrid, "停泊车辆 2 号车始终保持在原位停稳");
            Assert.IsTrue(mc1.IsPathCompleted, "1 号车应通过自主绕障重规划顺利到达目的地");
            Assert.AreEqual(new GridPoint(7, 5), r1.ConfirmedGrid, "1 号车最终地标应精准匹配目标点 (7, 5)");
        }

        [TestMethod]
        public void Scenario37_CollisionRobotGridTreatedAsDynamicObstacleAndBypassed()
        {
            // 验证碰撞小车物理栅格被后续车辆自动识别为动态障碍物并自动重规划避开。
            // r3: 后续正常行进车辆；snapshotBefore: 碰撞前的引擎快照；impassable: 不可通行网格集合；navRes: 绕行导航结果；mc3: 3号车运动控制器。
            var map = new GridMap(15, 15, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { LookaheadAuthorizationSteps = 3 });

            var r1 = new SimulatedRobot(1, 5.0f * 0.55f, 5.0f * 0.55f, 0f, 0.55f);
            var r2 = new SimulatedRobot(2, 5.2f * 0.55f, 5.0f * 0.55f, (float)Math.PI, 0.55f);
            var r3 = new SimulatedRobot(3, new GridPoint(2, 5), 0f, 0.55f);
            engine.SetRobots(new[] { r1, r2, r3 });

            engine.Start();
            engine.Step();

            Assert.IsTrue(engine.CollisionDetector.TotalCollisionCount > 0, "应触发碰撞事故");
            Assert.AreEqual(RobotMotionState.Stopped, r1.MotionState);
            Assert.AreEqual(RobotMotionState.Stopped, r2.MotionState);
            Assert.IsTrue(r1.HasCollided, "发生碰撞的 1 号车应被标记 HasCollided");
            Assert.IsTrue(r2.HasCollided, "发生碰撞的 2 号车应被标记 HasCollided");
            Assert.IsFalse(r3.HasCollided, "未碰撞的 3 号车不应被标记 HasCollided");

            var snapshotBefore = engine.BuildSnapshot();
            Assert.IsTrue(snapshotBefore.Robots.First(rb => rb.Id == 1).HasCollided, "快照中 1 号车应为碰撞状态以绘制红色徽标");

            var impassable = engine.GetImpassableGrids(3);
            Assert.IsTrue(impassable.Contains(new GridPoint(5, 5)), "碰撞小车的物理栅格 (5, 5) 必须被列入不可通行网格集合");

            var navRes = engine.NavigateRobot(3, new GridPoint(8, 5));
            Assert.IsTrue(navRes.Success, "3 号车应成功规划出绕行路线");
            Assert.IsFalse(navRes.Path.Contains(new GridPoint(5, 5)), "规划路线绝对不应包含事故车辆停驻的栅格 (5, 5)");

            var mc3 = engine.GetMotionController(3);

            for (int i = 0; i < 160 && !mc3.IsPathCompleted; i++)
            {
                engine.Step();
            }

            Assert.IsTrue(mc3.IsPathCompleted, "3 号车应顺利到达终点");
            Assert.AreEqual(new GridPoint(8, 5), r3.ConfirmedGrid, "3 号车最终地标应精准匹配目标点 (8, 5)");
        }

        [TestMethod]
        public void Scenario39_ThreeGridBlockDelayedReleasePreventsRearEndCollision()
        {
            // 验证三格移动闭塞延迟一格安全释放机制杜绝尾部侵入追尾。
            // g1: 航道网格1；g2: 航道网格2；g3: 航道网格3；g4: 航道网格4；blockReason: 阻塞原因。
            var resMgr = new GridReservationManager();
            var g1 = new GridPoint(2, 5);
            var g2 = new GridPoint(3, 5);
            var g3 = new GridPoint(4, 5);
            var g4 = new GridPoint(5, 5);

            resMgr.RegisterRobotInitialGrid(1, g1);
            resMgr.RegisterRobotInitialGrid(2, new GridPoint(1, 5));

            Assert.IsTrue(resMgr.TryAcquireStepAuthorization(1, g1, g2, out _));
            resMgr.UpdateOccupancyAndRelease(1, g1, g2, g2);

            Assert.IsTrue(resMgr.OccupiedGrids.ContainsKey(g1), "G1 在小车 1 刚到 G2 时必须继续被 1 号车占用锁定");
            Assert.AreEqual(1, resMgr.OccupiedGrids[g1]);
            Assert.IsFalse(resMgr.CanEnterGrid(2, g1, out string blockReason), "后方 2 号车此时尝试申请 G1 必须被拒绝");
            Assert.IsTrue(blockReason.Contains("占用"));

            Assert.IsTrue(resMgr.TryAcquireStepAuthorization(1, g2, g3, out _));
            resMgr.UpdateOccupancyAndRelease(1, g2, g3, g3);

            Assert.IsFalse(resMgr.OccupiedGrids.ContainsKey(g1), "小车 1 进入 G3 后 G1 终于安全释放");
            Assert.IsTrue(resMgr.OccupiedGrids.ContainsKey(g2), "小车 1 处于 G3 时身后的 G2 依然处于延迟保护锁定中");
            Assert.IsTrue(resMgr.CanEnterGrid(2, g1, out _), "2 号车此时可合法安全进入已彻底腾空的 G1");
        }

        [TestMethod]
        public void Scenario48_HighSpeedCruiseBrakingAtAuthorizedEndPreventsCollision()
        {
            // 验证小车全速行进时根据授权终点总物理距离提前平滑减速且绝不冲撞前方下一网格的静止小车。
            // maxAllowedX: 授权终点最大允许X；centerDist: 两车中心物理距离。
            var engine = new SimulationEngine(new GridMap(20, 20, 0.55f), new SimulationConfig
            {
                AutoReplanningOnDeadlock = false
            });

            var r1 = new SimulatedRobot(1, new GridPoint(2, 5), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(6, 5), 0f, 0.55f);
            engine.AddRobot(r1);
            engine.AddRobot(r2);

            engine.ReservationManager.RegisterRobotInitialGrid(1, new GridPoint(2, 5));
            engine.ReservationManager.RegisterRobotInitialGrid(2, new GridPoint(6, 5));

            var mc1 = engine.GetMotionController(1);
            var path = new List<GridPoint>
            {
                new GridPoint(2, 5),
                new GridPoint(3, 5),
                new GridPoint(4, 5),
                new GridPoint(5, 5),
                new GridPoint(6, 5),
                new GridPoint(7, 5)
            };

            mc1.SetPath(path, initialAuthorizedIndex: 3);

            for (int i = 0; i < 60; i++)
            {
                engine.StepSingleTick();
            }

            Assert.AreEqual(0f, r1.LinearVelocity, 1e-3f, "1 号小车应已在授权终点停稳");
            float maxAllowedX = (5.5f * 0.55f) + 0.01f;
            Assert.IsTrue(r1.Position.X <= maxAllowedX, $"1 号小车物理横坐标 {r1.Position.X:F3}m 绝不可冲出授权终点中心 {5.5f * 0.55f:F3}m");

            float centerDist = r1.Position.DistanceTo(r2.Position);
            Assert.IsTrue(centerDist >= 0.50f, $"两车中心物理距离 {centerDist:F3}m 必须保持在安全阈值 0.50m 以上");
            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "全流程绝不发生碰撞事故");
        }

        [TestMethod]
        public void Scenario123_HeadOnDeadlockWithNavigationConstraints_ResolvesSuccessfully()
        {
            // 验证携带导航意图约束的两车迎面死锁时成功触发重规划自愈脱困。
            // dropConstraint: 前往卸货点意图约束；returnConstraint: 返回等待区意图约束；breakSucceeded: 破环成功标志。
            var map = new GridMap(20, 20, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { LookaheadAuthorizationSteps = 3 });
            engine.DeadlockManager.StallThresholdSeconds = 0.2;
            engine.DeadlockManager.DeadlockConfirmationSeconds = 0.3;

            var r1 = new SimulatedRobot(1, new GridPoint(5, 5), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(6, 5), (float)Math.PI, 0.55f);
            engine.SetRobots(new[] { r1, r2 });

            var dropConstraint = new NavigationConstraint(NavigationIntent.MoveToDrop);
            var returnConstraint = new NavigationConstraint(NavigationIntent.ReturnToWaiting, new[] { new GridPoint(0, 0) });

            engine.LoadRobotPathWithCentering(1, new[] { new GridPoint(5, 5), new GridPoint(6, 5), new GridPoint(7, 5), new GridPoint(8, 5) }, 0, dropConstraint);
            engine.LoadRobotPathWithCentering(2, new[] { new GridPoint(6, 5), new GridPoint(5, 5), new GridPoint(4, 5), new GridPoint(3, 5) }, 0, returnConstraint);

            engine.Start();

            for (int i = 0; i < 40; i++)
            {
                engine.Step();
            }

            bool breakSucceeded = engine.LatestSnapshot.LogEvents.Any(l => l.Contains("外围单车破环成功") || l.Contains("死锁消解成功"));
            Assert.IsTrue(breakSucceeded, "携带导航约束的两车迎面死锁时，必须成功触发侧向变道或协同重规划");
            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "全流程不得发生碰撞");
        }

        [TestMethod]
        public void Scenario157_StraightSegmentReservationClampedAtCornerUntilTurnCompleted()
        {
            // 验证小车在长直道前瞻预约只到直道尽头拐角点，严格在拐角完成自旋转向后才解禁下一条直道的预约，且横向小车免遭隔空拦截。
            var map = new GridMap(20, 20, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig
            {
                FixedDeltaTime = 0.1f,
                LookaheadAuthorizationSteps = 4,
                EnableStraightSegmentLookaheadConstraint = true
            });

            // 1号车路径：向东直行至 (5, 1) 然后向南拐入垂直车道
            var path1 = new List<GridPoint>
            {
                new GridPoint(1, 1),
                new GridPoint(2, 1),
                new GridPoint(3, 1),
                new GridPoint(4, 1),
                new GridPoint(5, 1), // 拐角点 (索引 4)
                new GridPoint(5, 2), // 垂直新直道 (索引 5)
                new GridPoint(5, 3),
                new GridPoint(5, 4)
            };

            var robot1 = new SimulatedRobot(1, new GridPoint(1, 1), 0f, 0.55f);
            var robot2 = new SimulatedRobot(2, new GridPoint(5, 5), -(float)Math.PI * 0.5f, 0.55f); // 2号车在垂直车道向北
            engine.AddRobot(robot1);
            engine.AddRobot(robot2);

            engine.ReservationManager.RegisterRobotInitialGrid(robot1.Id, new GridPoint(1, 1));
            engine.ReservationManager.RegisterRobotInitialGrid(robot2.Id, new GridPoint(5, 5));

            robot1.Controller.SetPath(path1, initialAuthorizedIndex: 0, startTargetIndex: 1);

            // 1. 推进小车 1 的前瞻授权：由于开启直道尽头约束，授权应刚性封顶于拐角点 (5, 1) 索引 4
            engine.TrafficCoordinator.UpdateLookaheadAuthorizations(
                engine.Robots,
                engine.Robots.ToDictionary(r => r.Id, r => r.Controller),
                engine.ReservationManager,
                engine.Config,
                null,
                dt: 0.1f,
                simulationTime: 1.0f,
                logAction: null);

            Assert.AreEqual(4, robot1.Controller.AuthorizedIndex, "小车在长直道上的前瞻预约必须严格封顶于直道尽头拐角点 (5, 1)");
            Assert.IsFalse(engine.ReservationManager.ReservedGrids.ContainsKey(new GridPoint(5, 2)), "转弯后的新直道网格 (5, 2) 严禁被提前隔空预约！");

            // 2. 验证横向小车 2 可以顺利申请并获得 (5, 2) 的通行授权，完全不被拐角前的小车 1 阻挡
            bool r2Acquired = engine.ReservationManager.TryAcquireStepAuthorization(robot2.Id, new GridPoint(5, 3), new GridPoint(5, 2), out _);
            Assert.IsTrue(r2Acquired, "横向直行小车应能够顺利获取通行授权，免遭长直道小车幽灵拦截！");

            engine.ReservationManager.ReleaseRobotReservations(robot2.Id, new GridPoint(5, 5));

            // 3. 模拟小车 1 抵达拐角点 (5, 1) 并在原地完成自旋转向（车头朝南 0.5pi 停稳）
            robot1.TeleportForReset(new Pose2D((5 + 0.5f) * 0.55f, (1 + 0.5f) * 0.55f, (float)Math.PI * 0.5f));
            robot1.Controller.SetPath(path1, initialAuthorizedIndex: 4, startTargetIndex: 4);

            // 再次推进前瞻：因为已在拐角点完成转向对齐，门禁自动放行向下一条直道申请
            engine.TrafficCoordinator.UpdateLookaheadAuthorizations(
                engine.Robots,
                engine.Robots.ToDictionary(r => r.Id, r => r.Controller),
                engine.ReservationManager,
                engine.Config,
                null,
                dt: 0.1f,
                simulationTime: 2.0f,
                logAction: null);

            Assert.IsTrue(robot1.Controller.AuthorizedIndex > 4, "完成转向对齐后，小车必须成功解禁并前瞻预约下一条新直道！");
            Assert.IsTrue(engine.ReservationManager.ReservedGrids.ContainsKey(new GridPoint(5, 2)), "新直道 (5, 2) 在小车转向完成后正常获得安全预约");
        }
    }
}
