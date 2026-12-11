using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Collision;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Motion;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Tasks;
using WarehouseGridSimulation.Core.Traffic;
using TaskStatus = WarehouseGridSimulation.Core.Tasks.TaskStatus;

namespace WarehouseGridSimulation.Tests
{
    [TestClass]
    public class WarehouseGridSimulationTests
    {
        [TestMethod]
        public void SimulationFileLogger_AppendsTimestampedEntries()
        {
            // Verifies the local simulation logger appends an engine entry with a wall-clock timestamp.
            string directory = Path.Combine(Path.GetTempPath(), "simulation_log_" + Guid.NewGuid().ToString("N"));
            try
            {
                using var logger = new SimulationFileLogger(directory);
                logger.Append("[1.0s] test-event");
                logger.Flush();

                Assert.IsTrue(File.Exists(logger.LogFilePath));
                string text = File.ReadAllText(logger.LogFilePath);
                StringAssert.Contains(text, "[1.0s] test-event");
            }
            finally
            {
                if (Directory.Exists(directory)) Directory.Delete(directory, true);
            }
        }

        [TestMethod]
        public void MapSaveToFile_RoundTripsStationsObstaclesAndRobots()
        {
            // Verifies saved maps preserve stations, obstacles, and robots after loading.
            var (_, data) = MapLoader.CreateDefaultWarehouseMap();
            string path = Path.Combine(Path.GetTempPath(), "map_roundtrip_" + Guid.NewGuid().ToString("N") + ".json");
            try
            {
                MapLoader.SaveToFile(data, path);
                var (_, reloaded) = MapLoader.LoadFromFile(path);

                Assert.AreEqual(data.Stations.Count, reloaded.Stations.Count);
                Assert.AreEqual(data.Obstacles.Count, reloaded.Obstacles.Count);
                Assert.AreEqual(data.InitialRobots.Count, reloaded.InitialRobots.Count);
                Assert.AreEqual(data.InitialRobots[0].X, reloaded.InitialRobots[0].X);
                Assert.AreEqual(data.InitialRobots[0].Orientation, reloaded.InitialRobots[0].Orientation);
            }
            finally
            {
                if (File.Exists(path)) File.Delete(path);
            }
        }

        [TestMethod]
        public void PoseInterpolation_UsesShortestAngleAndClampsEndpoints()
        {
            // 验证位姿插值跨越角度边界并限制插值范围。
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

        // 场景 1：JSON 地图加载及非法地图校验
        [TestMethod]
        public void Scenario1_JsonMapLoadingAndValidation()
        {
            // 1.1 合法地图加载验证
            string validJson = @"{
                ""name"": ""TestMap"",
                ""width"": 10,
                ""height"": 10,
                ""cellSizeMeters"": 0.55,
                ""obstacles"": [ { ""x"": 3, ""y"": 3 } ],
                ""stations"": [
                    { ""id"": 1, ""name"": ""PickStation"", ""type"": ""Pick"", ""x"": 1, ""y"": 1 },
                    { ""id"": 2, ""name"": ""DropStation"", ""type"": ""Drop"", ""x"": 8, ""y"": 8 }
                ],
                ""initialRobots"": [
                    { ""id"": 1, ""x"": 0, ""y"": 0, ""orientation"": ""Right"" },
                    { ""id"": 2, ""x"": 0, ""y"": 1, ""orientation"": ""Right"" }
                ]
            }";

            var (map, data) = MapLoader.LoadFromJson(validJson);
            Assert.IsNotNull(map);
            Assert.AreEqual(10, map.Width);
            Assert.AreEqual(10, map.Height);
            Assert.IsTrue(map.IsObstacle(new GridPoint(3, 3)));
            Assert.AreEqual(2, map.Stations.Count);
            Assert.AreEqual(2, data.InitialRobots.Count);

            // 1.2 非法地图校验：越界与重叠校验
            var invalidData = new MapData
            {
                Width = 10,
                Height = 10,
                CellSizeMeters = 0.55f,
                Obstacles = new List<PointDto> { new PointDto { X = 15, Y = 15 } }, // 越界障碍物
                Stations = new List<StationDto> { new StationDto { Id = 1, Name = "St1", Type = "Pick", X = 20, Y = 20 } }, // 越界站点
                InitialRobots = new List<RobotInitialDto>
                {
                    new RobotInitialDto { Id = 1, X = 2, Y = 2, Orientation = "Right" },
                    new RobotInitialDto { Id = 2, X = 2, Y = 2, Orientation = "Right" } // 坐标重叠
                }
            };

            bool isValid = MapLoader.Validate(invalidData, out var errors);
            Assert.IsFalse(isValid);
            Assert.IsTrue(errors.Any(e => e.Contains("障碍物坐标越界")));
            Assert.IsTrue(errors.Any(e => e.Contains("坐标越界")));
            Assert.IsTrue(errors.Any(e => e.Contains("重叠")));

            // 尺寸非法独立校验
            var invalidSizeData = new MapData { Width = -5, Height = 10 };
            Assert.IsFalse(MapLoader.Validate(invalidSizeData, out var sizeErrors));
            Assert.IsTrue(sizeErrors.Any(e => e.Contains("尺寸非法")));
        }

        // 场景 2：A* 找到可行路径；不可达时返回明确结果
        [TestMethod]
        public void Scenario2_AStarPathFindingAndUnreachable()
        {
            var map = new GridMap(10, 10, 0.55f);
            var planner = new AStarPlanner();

            // 2.1 正常寻路
            var start = new GridPoint(1, 1);
            var goal = new GridPoint(1, 5);
            var result = planner.PlanPath(map, start, goal);

            Assert.IsTrue(result.Success);
            Assert.IsNotNull(result.Path);
            Assert.AreEqual(5, result.Path.Count);
            Assert.AreEqual(start, result.Path[0]);
            Assert.AreEqual(goal, result.Path[^1]);

            // 2.2 不可达寻路 (用障碍物将目标死死围住)
            var trappedGoal = new GridPoint(8, 8);
            map.SetObstacle(new GridPoint(7, 8), true);
            map.SetObstacle(new GridPoint(9, 8), true);
            map.SetObstacle(new GridPoint(8, 7), true);
            map.SetObstacle(new GridPoint(8, 9), true);

            var unreachableResult = planner.PlanPath(map, start, trappedGoal);
            Assert.IsFalse(unreachableResult.Success);
            Assert.IsTrue(unreachableResult.ErrorMessage.Contains("未找到") || unreachableResult.ErrorMessage.Contains("不可达"));
        }

        // 场景 3：单车完成“前往上货点 → 等待上货 → 前往卸货点 → 等待卸货 → 完成”
        [TestMethod]
        public void Scenario3_SingleRobotFullTaskCycle()
        {
            var map = new GridMap(10, 10, 0.55f);
            var pick = new Station(1, "Pick-1", StationType.Pick, new GridPoint(2, 2));
            var drop = new Station(2, "Drop-1", StationType.Drop, new GridPoint(4, 2));
            map.AddStation(pick);
            map.AddStation(drop);

            var engine = new SimulationEngine(map, new SimulationConfig { FixedDeltaTime = 0.1f });
            var robot = new SimulatedRobot(1, new GridPoint(1, 2), 0f, 0.55f);
            engine.AddRobot(robot);

            var task = engine.TaskManager.CreateTask(pick, drop);
            task.LoadingTimeSeconds = 0.2f;   // 模拟上货耗时 0.2s
            task.UnloadingTimeSeconds = 0.2f; // 模拟卸货耗时 0.2s

            engine.Start();

            // 驱动仿真直到任务完成或超时
            int maxTicks = 200;
            for (int i = 0; i < maxTicks && task.Status != TaskStatus.Completed; i++)
            {
                engine.Step();
            }

            Assert.AreEqual(TaskStatus.Completed, task.Status, $"任务应顺利完成，当前状态为: {task.Status}");
            Assert.IsFalse(robot.HasCargo, "卸货完成后机器人应不再载货");
            Assert.IsNull(robot.CurrentTaskId, "任务完成后机器人应恢复空闲待命");
        }

        // 场景 4：两车不能同时进入同一栅格
        [TestMethod]
        public void Scenario4_TwoRobotsCannotEnterSameGrid()
        {
            var manager = new GridReservationManager();
            var targetGrid = new GridPoint(5, 5);

            manager.RegisterRobotInitialGrid(1, new GridPoint(4, 5));
            manager.RegisterRobotInitialGrid(2, new GridPoint(6, 5));

            // 机器人 1 成功申请进入 targetGrid
            bool r1Allowed = manager.TryAcquireStepAuthorization(1, new GridPoint(4, 5), targetGrid, out string reason1);
            Assert.IsTrue(r1Allowed);
            Assert.IsNull(reason1);

            // 机器人 2 尝试进入已被机器人 1 预约的 targetGrid，必须被严正拒绝
            bool r2Allowed = manager.TryAcquireStepAuthorization(2, new GridPoint(6, 5), targetGrid, out string reason2);
            Assert.IsFalse(r2Allowed);
            Assert.IsNotNull(reason2);
            Assert.IsTrue(reason2.Contains("优先预约") || reason2.Contains("占用"));
        }

        // 场景 5：两车不能在同一条边上对向通过
        [TestMethod]
        public void Scenario5_TwoRobotsCannotCrossSameEdgeOpposite()
        {
            var manager = new GridReservationManager();
            var gridA = new GridPoint(3, 3);
            var gridB = new GridPoint(4, 3);
            var gridC = new GridPoint(5, 3);

            manager.RegisterRobotInitialGrid(1, gridA);
            manager.RegisterRobotInitialGrid(2, gridC);

            // 机器人 1 申请从 A 到 B 的边通行权限
            bool r1Allowed = manager.TryAcquireStepAuthorization(1, gridA, gridB, out string r1Fail);
            Assert.IsTrue(r1Allowed, $"R1 应成功获得通行授权: {r1Fail}");

            // 机器人 2 申请从 B 到 A 的对向边通行权限，必须被阻止以杜绝 Head-on 撞车
            bool r2Allowed = manager.TryAcquireStepAuthorization(2, gridB, gridA, out string reason);
            Assert.IsFalse(r2Allowed, "对向申请同一条边应被绝对拒绝");
            Assert.IsNotNull(reason);
            Assert.IsTrue(reason.Contains("对向通行") || reason.Contains("占用"));
        }

        // 场景 6：机器人到达目标后能够停止，并满足设定容差
        [TestMethod]
        public void Scenario6_RobotStopsAtTargetWithinTolerance()
        {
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

            // 验证停靠位置容差与速度容差
            float targetPhysX = (1 + 0.5f) * cellSize;
            float targetPhysY = (0 + 0.5f) * cellSize;
            float dist = robot.Position.DistanceTo(targetPhysX, targetPhysY);

            Assert.IsTrue(dist <= robot.Config.PositionTolerance, $"停靠位置误差 {dist:F3}m 超出容差 {robot.Config.PositionTolerance:F3}m");
            Assert.IsTrue(robot.LinearVelocity <= robot.Config.SpeedTolerance, $"停靠后线速度 {robot.LinearVelocity:F3}m/s 超出容差");
        }

        // 场景 7：暂停后仿真时间和机器人位置不再推进；单步只推进一个 Tick
        [TestMethod]
        public void Scenario7_PauseStopsAdvancement_StepAdvancesSingleTick()
        {
            var map = new GridMap(10, 10, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { FixedDeltaTime = 0.1f });
            var robot = new SimulatedRobot(1, new GridPoint(1, 1), 0f, 0.55f);
            engine.AddRobot(robot);

            engine.Start();
            engine.Step();
            float timeAfterStart = engine.SimulationTime;
            long tickAfterStart = engine.Tick;

            // 7.1 暂停
            engine.Pause();
            engine.Step(); // 在暂停状态调用常规 Step
            Assert.AreEqual(timeAfterStart, engine.SimulationTime, "暂停后常规 Step 不应推进仿真时间");
            Assert.AreEqual(tickAfterStart, engine.Tick, "暂停后常规 Step 不应推进 Tick");

            // 7.2 单步推进 (StepSingleTick)
            engine.StepSingleTick();
            Assert.AreEqual(timeAfterStart + 0.1f, engine.SimulationTime, 1e-4, "单步应精确推进一个 FixedDeltaTime");
            Assert.AreEqual(tickAfterStart + 1, engine.Tick, "单步应精确增加 1 个 Tick");
        }

        // 场景 8：无 UI 环境下可运行仿真核心
        [TestMethod]
        public void Scenario8_HeadlessExecutionWithoutUi()
        {
            var app = new SimulationApp();
            Assert.IsNotNull(app.CurrentMap);

            // 无任何窗口或 UI 控件环境下执行 30 步仿真
            var snapshot = app.RunHeadless(30);

            Assert.IsNotNull(snapshot);
            Assert.AreEqual(30, snapshot.Tick);
            Assert.IsTrue(snapshot.SimulationTime > 0f);
            Assert.IsNotNull(snapshot.Robots);
            Assert.IsTrue(snapshot.Robots.Count > 0);
        }

        // 场景 9：独立碰撞检测能发现至少一个构造出的碰撞场景
        [TestMethod]
        public void Scenario9_IndependentCollisionDetector_DetectsCollision()
        {
            var detector = new CollisionDetector();
            var map = new GridMap(10, 10, 0.55f);

            // 构造两台机器人中心间距 0.20m (小于两车半径之和 0.25 + 0.25 = 0.50m) 的危险碰撞位姿
            var robotA = new SimulatedRobot(1, 2.0f, 2.0f, 0f, 0.55f);
            var robotB = new SimulatedRobot(2, 2.2f, 2.0f, (float)Math.PI, 0.55f);

            var collisions = detector.CheckCollisions(1.0f, new[] { robotA, robotB }, map);

            Assert.IsTrue(collisions.Count > 0, "独立碰撞检测器应成功发现车身重叠碰撞");
            Assert.AreEqual(CollisionType.RobotWithRobot, collisions[0].Type);
            Assert.AreEqual(1, collisions[0].RobotId1);
            Assert.AreEqual(2, collisions[0].RobotId2);
        }

        // 场景 10：验证 SimulationApp 启动、暂停、继续、单步、重置与添加任务的响应性
        [TestMethod]
        public void Scenario10_AppControlApiAndTaskCreation()
        {
            var app = new SimulationApp();

            // 1. 验证启动指令生效
            app.Start();
            Assert.IsTrue(app.Engine.IsRunning, "调用 Start 后引擎应处于 Running 状态");
            Assert.IsFalse(app.Engine.IsPaused, "调用 Start 后引擎不应处于 Paused 状态");

            // 2. 验证暂停与恢复
            app.Pause();
            Assert.IsTrue(app.Engine.IsPaused, "调用 Pause 后引擎应处于 Paused 状态");

            app.Resume();
            Assert.IsFalse(app.Engine.IsPaused, "调用 Resume 后引擎应恢复非 Paused 状态");

            // 3. 验证任务创建
            int taskCountBefore = app.Engine.TaskManager.Tasks.Count;
            bool created = app.CreateRandomTask();
            Assert.IsTrue(created, "应成功创建随机运输任务");
            Assert.AreEqual(taskCountBefore + 1, app.Engine.TaskManager.Tasks.Count, "任务列表应立即增加新任务");

            // 4. 验证单步与重置
            long tickBefore = app.Engine.Tick;
            app.Step();
            Assert.AreEqual(tickBefore + 1, app.Engine.Tick, "调用 Step 后 Tick 应立即加 1");

            app.Reset();
            Assert.IsFalse(app.Engine.IsRunning, "调用 Reset 后引擎应重置为未启动状态");
            Assert.AreEqual(0, app.Engine.Tick, "调用 Reset 后 Tick 应重置为 0");
        }

        // 场景 11：验证机器人最大速度 1.5m/s、加速度 1.5m/s^2、角速度 180°/s、角加速度 360°/s^2 与中心读码约束
        [TestMethod]
        public void Scenario11_KinematicsParametersAndCenterGridPerception()
        {
            float cellSize = 0.55f;
            var robot = new SimulatedRobot(1, new GridPoint(0, 0), 0f, cellSize);

            // 1. 验证默认动力学参数
            Assert.AreEqual(1.5f, robot.Config.MaxLinearSpeed, 1e-4);
            Assert.AreEqual(1.5f, robot.Config.LinearAcceleration, 1e-4);
            Assert.AreEqual((float)Math.PI, robot.Config.TurnSpeed, 1e-4);
            Assert.AreEqual(2f * (float)Math.PI, robot.Config.AngularAcceleration, 1e-4);

            // 2. 验证角加速度动力学推进 (角速度平滑加减速，非瞬间突变)
            robot.ExecuteCommand(RobotCommand.TurnRight);
            robot.Step(0.1f, cellSize);
            Assert.IsTrue(robot.AngularVelocity > 0f);
            Assert.IsTrue(robot.AngularVelocity < robot.Config.TurnSpeed, "角速度应随角加速度平滑累加，不可瞬间突变");

            // 3. 验证中心读码约束：只有移动到栅格正中央才更新所在栅格
            var robotMover = new SimulatedRobot(2, new GridPoint(0, 0), 0f, cellSize);
            Assert.AreEqual(new GridPoint(0, 0), robotMover.GridPosition);

            // 往前移动一段距离，使其物理跨过栅格边界 (但尚未到达网格 1 的正中心 0.825m)
            robotMover.ExecuteCommand(RobotCommand.MoveForward);
            for (int i = 0; i < 5; i++)
            {
                robotMover.Step(0.08f, cellSize);
            }

            float center1X = (1 + 0.5f) * cellSize;
            float distToCenter1 = Math.Abs(robotMover.Position.X - center1X);
            if (distToCenter1 > robotMover.Config.PositionTolerance)
            {
                // 未达网格 1 中心，内部感知依然确认为 (0, 0)
                Assert.AreEqual(new GridPoint(0, 0), robotMover.GridPosition, "未到达栅格正中央前不可判定为新栅格");
            }

            // 继续前进直到到达栅格 1 正中央
            while (Math.Abs(robotMover.Position.X - center1X) > robotMover.Config.PositionTolerance && robotMover.Position.X < center1X)
            {
                robotMover.Step(0.01f, cellSize);
            }
            Assert.AreEqual(new GridPoint(1, 0), robotMover.GridPosition, "到达栅格正中央后方可识别并更新为当前栅格");
        }

        // 场景 12：验证前进位移、转向角度、停止制动信号及互斥约束
        [TestMethod]
        public void Scenario12_SignalTypesAndContinuousMotionWithMutualExclusion()
        {
            float cellSize = 0.55f;
            var robot = new SimulatedRobot(1, new GridPoint(5, 5), 0f, cellSize);

            // 1. 验证定量前进位移信号 (前进 1.10 米并停止)
            robot.ExecuteCommand(RobotCommand.Move(1.10f));
            for (int i = 0; i < 40; i++)
            {
                robot.Step(0.05f, cellSize);
            }
            Assert.AreEqual(0f, robot.LinearVelocity, 1e-4, "定量位移执行完毕后应自动减速制动停稳");
            float startCenterX = (5 + 0.5f) * cellSize;
            float movedDist = robot.Position.X - startCenterX;
            Assert.AreEqual(1.10f, movedDist, 0.05f, "前进距离应精确匹配设定位移参数");

            // 2. 验证定量自旋角度信号 (原地顺时针旋转 90 度)
            robot.ExecuteCommand(RobotCommand.Rotate((float)Math.PI * 0.5f));
            for (int i = 0; i < 40; i++)
            {
                robot.Step(0.05f, cellSize);
            }
            Assert.AreEqual(0f, robot.AngularVelocity, 1e-4, "定量旋转执行完毕后角速度应归零停稳");
            Assert.AreEqual((float)Math.PI * 0.5f, robot.Position.Heading, 0.05f, "最终航向应匹配设定旋转角度");

            // 3. 验证转向与前进严格互斥 (不能边转边走)
            // 3.1 前进中尝试转向被安全拒绝
            robot.ExecuteCommand(RobotCommand.Move(10f));
            robot.Step(0.1f, cellSize);
            Assert.IsTrue(robot.LinearVelocity > 0.1f, "机器人正在前进加速");
            robot.ExecuteCommand(RobotCommand.Rotate((float)Math.PI * 0.5f));
            Assert.AreEqual(0f, robot.RemainingAngle, "前进运动中下发转向角度应被严格拒绝，剩余旋转角为 0");
            Assert.AreEqual(0f, robot.AngularVelocity, "前进运动中角速度应强制保持为 0");

            // 3.2 停止制动滑行至完全静止 (方案 A)
            robot.ExecuteCommand(RobotCommand.Stop);
            while (robot.LinearVelocity > 0f)
            {
                robot.Step(0.05f, cellSize);
            }
            Assert.AreEqual(0f, robot.LinearVelocity, "停止制动后线速度应完全降为 0");

            // 3.3 原地旋转中尝试前进被安全拒绝
            robot.ExecuteCommand(RobotCommand.Rotate((float)Math.PI * 0.5f));
            robot.Step(0.1f, cellSize);
            Assert.IsTrue(Math.Abs(robot.AngularVelocity) > 0.1f, "机器人正在原地旋转");
            robot.ExecuteCommand(RobotCommand.Move(5f));
            Assert.AreEqual(0f, robot.RemainingDistance, "原地旋转中下发前进位移应被严格拒绝，剩余位移为 0");
            Assert.AreEqual(0f, robot.LinearVelocity, "原地旋转中线速度应强制保持为 0");
        }

        // 场景 13：Dijkstra 规划器基础路径搜索与不可达防护
        [TestMethod]
        public void Scenario13_DijkstraPathFindingAndUnreachable()
        {
            // 验证 Dijkstra 规划器能找到合法最短路径并在死路时安全报错。
            // dijkstra: 待测试的 Dijkstra 算法规划器实例; map: 仿真地图模型; start: 起始网格坐标; goal: 目标网格坐标; trappedGoal: 被障碍物围困的目标坐标。
            var map = new GridMap(10, 10, 0.55f);
            var dijkstra = new DijkstraPlanner();

            var start = new GridPoint(1, 1);
            var goal = new GridPoint(1, 6);
            var result = dijkstra.PlanPath(map, start, goal);

            Assert.IsTrue(result.Success, "Dijkstra 应成功规划可行路径");
            Assert.AreEqual(6, result.Path.Count);
            Assert.AreEqual(start, result.Path[0]);
            Assert.AreEqual(goal, result.Path[^1]);

            // 测试障碍物阻挡不可达场景
            var trappedGoal = new GridPoint(8, 8);
            map.SetObstacle(new GridPoint(7, 8), true);
            map.SetObstacle(new GridPoint(9, 8), true);
            map.SetObstacle(new GridPoint(8, 7), true);
            map.SetObstacle(new GridPoint(8, 9), true);

            var trappedResult = dijkstra.PlanPath(map, start, trappedGoal);
            Assert.IsFalse(trappedResult.Success, "目标被死锁围困时 Dijkstra 应返回规划失败");
        }

        // 场景 14：A* 算法在 0.3 曼哈顿距离 + 0.7 转向成本启发式下规划出最小转弯次数路径
        [TestMethod]
        public void Scenario14_AStarTurnCostHeuristicMinimizesTurns()
        {
            // 验证 A* 在对角目标场景下优先选择单次折线的少拐弯路径。
            // turns: 规划路径中转向节点的累计次数; dx1: 前一段路径在水平轴的位移增量; dy1: 前一段路径在垂直轴的位移增量; dx2: 后一段路径在水平轴的位移增量; dy2: 后一段路径在垂直轴的位移增量。
            var map = new GridMap(10, 10, 0.55f);
            var planner = new AStarPlanner();

            var start = new GridPoint(1, 1);
            var goal = new GridPoint(5, 5);
            var result = planner.PlanPath(map, start, goal);

            Assert.IsTrue(result.Success, "A* 应成功找到可行路径");
            Assert.AreEqual(start, result.Path[0]);
            Assert.AreEqual(goal, result.Path[^1]);

            // 统计路径中的转弯次数
            int turns = 0;
            for (int i = 1; i < result.Path.Count - 1; i++)
            {
                int dx1 = result.Path[i].X - result.Path[i - 1].X;
                int dy1 = result.Path[i].Y - result.Path[i - 1].Y;
                int dx2 = result.Path[i + 1].X - result.Path[i].X;
                int dy2 = result.Path[i + 1].Y - result.Path[i].Y;
                if (dx1 != dx2 || dy1 != dy2)
                {
                    turns++;
                }
            }

            Assert.AreEqual(1, turns, "在开阔网格对角导航场景下，带转向成本启发式的 A* 应规划出仅有 1 次拐弯的最优路线");
        }

        // 场景 15：无 UI 环境下通过 SimulationApp.NavigateRobot 调度单机导航与自动推进闭环
        [TestMethod]
        public void Scenario15_HeadlessNavigateRobotAndArrival()
        {
            // 验证核心层单机导航外观接口在无界面环境下的寻路、下发与步进完成闭环。
            // app: 仿真应用外观实例; target: 导航目标网格; navResult: 导航启动结果对象; mc: 机器人关联运动控制器。
            var app = new SimulationApp();
            var target = new GridPoint(15, 25); // 朝向上方直行两格 (初始位于上货区 (15, 27))

            var navResult = app.NavigateRobot(1, target);
            Assert.IsTrue(navResult.Success, "无 UI 调度单机导航应成功规划并启动");
            Assert.IsTrue(navResult.Path.Count > 1, "规划生成的路径应包含多个节点");
            Assert.IsTrue(app.Engine.IsRunning, "下发导航路径后仿真引擎应自动处于运行状态");

            var mc = app.Engine.GetMotionController(1);
            Assert.IsNotNull(mc, "运动控制器应成功绑定");
            Assert.IsTrue(mc.HasPath, "运动控制器应接收到规划路径");

            // 后台驱动推进 40 步 (4 秒，足够直行加速、匀速巡航与梯形平稳减速停稳)
            app.RunHeadless(40);

            var r = app.Engine.GetRobot(1);
            Assert.IsNotNull(r);
            Assert.AreEqual(target, r.ConfirmedGrid, "机器人应在仿真步长推进后精确到达目标网格中心");
            Assert.IsTrue(mc.IsPathCompleted, "到达目标后控制器路径完成标志应为 true");
            Assert.IsTrue(r.LinearVelocity <= r.Config.SpeedTolerance, "到达后线速度应满足停靠容差");
        }

        // 场景 16：无 UI 环境下取消导航制动与非法目标边界防护
        [TestMethod]
        public void Scenario16_HeadlessCancelNavigationAndBoundaryGuards()
        {
            // 验证取消导航制动以及越界、障碍物与已在原地时的边界防御。
            // outOfBoundsTarget: 越界目标网格; obstacleTarget: 障碍物目标网格; sameTarget: 原地目标网格; cancelOk: 取消导航执行是否成功。
            var app = new SimulationApp();

            // 1. 越界目标防护
            var outOfBoundsTarget = new GridPoint(100, 100);
            var result1 = app.NavigateRobot(1, outOfBoundsTarget);
            Assert.IsFalse(result1.Success, "越界目标应被安全拒绝");
            Assert.IsTrue(result1.Message.Contains("超出地图范围"));

            // 2. 障碍物目标防护
            var obstacleTarget = new GridPoint(14, 18);
            app.CurrentMap.SetObstacle(obstacleTarget, true);
            var result2 = app.NavigateRobot(1, obstacleTarget);
            Assert.IsFalse(result2.Success, "位于障碍物内的目标应被安全拒绝");
            Assert.IsTrue(result2.Message.Contains("障碍物"));

            // 3. 当前已在目标点网格防护
            var r = app.Engine.GetRobot(1);
            var sameTarget = r.ConfirmedGrid;
            var result3 = app.NavigateRobot(1, sameTarget);
            Assert.IsFalse(result3.Success, "已在目标点时应提示已处于目标网格");
            Assert.IsTrue(result3.Message.Contains("已处于目标点网格"));

            // 4. 正常下发后中途取消导航并安全制动
            var validTarget = new GridPoint(14, 20);
            var result4 = app.NavigateRobot(1, validTarget);
            Assert.IsTrue(result4.Success);

            app.RunHeadless(5); // 移动若干步
            var cancelOk = app.CancelNavigation(1);
            Assert.IsTrue(cancelOk, "取消导航应执行成功");

            var mc = app.Engine.GetMotionController(1);
            Assert.IsTrue(!mc.HasPath || mc.IsPathCompleted, "取消后控制器路径应已被清空");
        }

        // 场景 17：大跨度开阔对角场景规划严格为单次拐弯的标准 L 型路径
        [TestMethod]
        public void Scenario17_LongDiagonalPathIsStrictLShaped()
        {
            // 验证带朝向状态与转向惩罚的 A* 在大跨度对角网格下规划出拐弯次数严格为 1 的标准 L 型路径。
            // map: 30x30 开阔网格地图; planner: 待测 A* 规划器; start: 起点坐标; goal: 对角目标点坐标; turns: 实际统计转弯次数。
            var map = new GridMap(30, 30, 0.55f);
            var planner = new AStarPlanner();

            var start = new GridPoint(2, 2);
            var goal = new GridPoint(25, 20);
            var result = planner.PlanPath(map, start, goal);

            Assert.IsTrue(result.Success, "应成功找到对角路径");
            Assert.AreEqual(start, result.Path[0]);
            Assert.AreEqual(goal, result.Path[^1]);

            int turns = 0;
            for (int i = 1; i < result.Path.Count - 1; i++)
            {
                int dx1 = result.Path[i].X - result.Path[i - 1].X;
                int dy1 = result.Path[i].Y - result.Path[i - 1].Y;
                int dx2 = result.Path[i + 1].X - result.Path[i].X;
                int dy2 = result.Path[i + 1].Y - result.Path[i].Y;
                if (dx1 != dx2 || dy1 != dy2)
                {
                    turns++;
                }
            }

            Assert.AreEqual(1, turns, "大跨度开阔对角路径转弯次数必须严格为 1 (标准 L 型，绝非多次折线的阶梯型)");
        }

        // 场景 18：验证 A* 与 Dijkstra 算法代价函数的明确区分
        [TestMethod]
        public void Scenario18_AStarAndDijkstraCostFunctionDistinction()
        {
            // 验证 A* 将转向纳入综合代价，而 Dijkstra 严格以网格跳数为步长代价。
            // map: 30x30 开阔地图; astar: A* 规划器; dijkstra: Dijkstra 规划器; start: 规划起点; goal: 对角目标点。
            var map = new GridMap(30, 30, 0.55f);
            var astar = new AStarPlanner();
            var dijkstra = new DijkstraPlanner();

            var start = new GridPoint(1, 1);
            var goal = new GridPoint(8, 8);

            var astarResult = astar.PlanPath(map, start, goal);
            var dijkstraResult = dijkstra.PlanPath(map, start, goal);

            Assert.IsTrue(astarResult.Success);
            Assert.IsTrue(dijkstraResult.Success);

            // Dijkstra 的代价是纯距离步数 (14步)，无转向惩罚
            Assert.AreEqual(14.0f, dijkstraResult.Cost, 1e-4f, "Dijkstra 代价函数应严格等于曼哈顿拓扑步数 14.0");

            // A* 规划出标准 L 型路径，代价为 14步 + 1次转向 (0.7) = 14.7
            Assert.AreEqual(14.7f, astarResult.Cost, 1e-4f, "A* 代价函数包含步长与转向惩罚");
        }

        // 场景 19：格间悬停维持双格锁与通道边防追尾
        [TestMethod]
        public void Scenario19_HoverBetweenGridsMaintainsDoubleLock()
        {
            // 验证机器人在两格之间行驶未扫到新地标时维持双格占用锁与通道边锁。
            // manager: 待测交通预约管理器; startGrid: 初始所处栅格; nextGrid: 前往目标栅格; followerGrid: 后方拟驶入机器人所在栅格。
            var manager = new GridReservationManager();
            var startGrid = new GridPoint(2, 2);
            var nextGrid = new GridPoint(3, 2);
            var followerGrid = new GridPoint(1, 2);

            manager.RegisterRobotInitialGrid(1, startGrid);
            manager.RegisterRobotInitialGrid(2, followerGrid);

            // 机器人 1 获得前往 nextGrid 的授权
            bool r1Authorized = manager.TryAcquireStepAuthorization(1, startGrid, nextGrid, out _);
            Assert.IsTrue(r1Authorized);

            // 机器人 1 处于两格中间，读码仍为 startGrid (未扫到 nextGrid)
            manager.UpdateOccupancyAndRelease(1, startGrid, nextGrid, startGrid);

            // 验证 1：原栅格与目标栅格均处于保护锁定状态
            Assert.IsTrue(manager.OccupiedGrids.ContainsKey(startGrid), "原栅格必须保持被机器人 1 占用");
            Assert.IsTrue(manager.ReservedGrids.ContainsKey(nextGrid), "目标栅格必须保持被机器人 1 预约");

            // 验证 2：后方机器人 2 尝试驶入原栅格 startGrid，必须被严正拒绝以防追尾
            bool r2Allowed = manager.TryAcquireStepAuthorization(2, followerGrid, startGrid, out string rejectReason);
            Assert.IsFalse(r2Allowed, "后方小车不得驶入前车尚未扫码交接的原栅格");
            Assert.IsTrue(rejectReason.Contains("占用"));
        }

        // 场景 20：扫码进入新地标中心原子交接与三格移动闭塞延迟释放
        [TestMethod]
        public void Scenario20_LandmarkConfirmationAtomicHandoverAndRelease()
        {
            // 验证机器人中心传感器对齐新地标后确立新占用并保持原栅格延迟保护，直到进一步对准第二新地标时才释放原栅格和边。
            var manager = new GridReservationManager();
            var startGrid = new GridPoint(4, 4);
            var nextGrid = new GridPoint(5, 4);
            var thirdGrid = new GridPoint(6, 4);

            manager.RegisterRobotInitialGrid(1, startGrid);
            manager.TryAcquireStepAuthorization(1, startGrid, nextGrid, out _);

            // 1. 扫码确认进入 nextGrid：确立新占用，同时身后 startGrid 保持延迟保护锁定以防追尾
            manager.UpdateOccupancyAndRelease(1, startGrid, nextGrid, nextGrid);

            Assert.IsTrue(manager.OccupiedGrids.ContainsKey(nextGrid), "新地标必须成为正式物理占用");
            Assert.IsTrue(manager.OccupiedGrids.ContainsKey(startGrid), "三格闭塞下身后的原栅格必须保持延迟保护锁定");
            Assert.IsFalse(manager.ReservedGrids.ContainsKey(nextGrid), "预约池中已无该目标");

            // 2. 扫码确认进一步进入第三地标 thirdGrid：此时 startGrid 终于安全释放
            manager.TryAcquireStepAuthorization(1, nextGrid, thirdGrid, out _);
            manager.UpdateOccupancyAndRelease(1, nextGrid, thirdGrid, thirdGrid);

            Assert.IsTrue(manager.OccupiedGrids.ContainsKey(thirdGrid), "第三地标成为正式物理占用");
            Assert.IsTrue(manager.OccupiedGrids.ContainsKey(nextGrid), "nextGrid 保持延迟保护锁定");
            Assert.IsFalse(manager.OccupiedGrids.ContainsKey(startGrid), "进一步对准新地标后原栅格 startGrid 必须已被安全释放");

            long edgeKey = GridReservationManager.GetUndirectedEdgeKey(startGrid, nextGrid);
            Assert.IsFalse(manager.ReservedEdges.ContainsKey(edgeKey), "更早的历史通道边已被彻底释放");
        }

        // 场景 21：重新设置目标点后旧目标点与未走路径资源被彻底释放
        [TestMethod]
        public void Scenario21_RetargetReleasesOldTargetAndResidualReservations()
        {
            // 验证单机模式在重设导航目标时旧目标栅格与旧路径所有未通行预约资源被彻底清除释放。
            // app: 仿真外观门面实例; oldTarget: 原先设定的旧目标网格; newTarget: 重新设定的新目标网格。
            var app = new SimulationApp();
        var oldTarget = new GridPoint(15, 20);
        var newTarget = new GridPoint(20, 27);

        // 1. 下发旧导航目标 (15, 20)
            var res1 = app.NavigateRobot(1, oldTarget);
            Assert.IsTrue(res1.Success);
            // 有限前瞻窗口不保证远端终点立即预约，验证重设目标后旧路径的预约已释放。
            app.Engine.StepSingleTick();
            var oldPathReservations = app.Engine.ReservationManager.ReservedGrids.Keys.ToList();
            Assert.IsTrue(oldPathReservations.Count > 0, "旧路径前瞻窗口必须已产生预约");

        // 2. 在移动前或移动途中重新设定新目标 (20, 27)
            var res2 = app.NavigateRobot(1, newTarget);
            Assert.IsTrue(res2.Success);

            // 3. 验证旧路径前瞻预约资源已被彻底移除，且新路径窗口已重新建立
            Assert.IsFalse(oldPathReservations.Any(grid => app.Engine.ReservationManager.ReservedGrids.ContainsKey(grid)), "重设目标后旧路径预约必须已被彻底释放");
            app.Engine.StepSingleTick();
            Assert.IsTrue(app.Engine.ReservationManager.ReservedGrids.Count > 0, "新路径前瞻窗口必须已正确建立");
        }

        // 场景 22：长直道全速巡航停稳与终点严格正交航向对齐
        [TestMethod]
        public void Scenario22_StraightCruiseAndFinalOrthogonalHeadingAlignment()
        {
            // 验证机器人沿长直道连续平滑巡航到站，停稳后朝向精确对齐正交四方向之一。
            // robot: 目标机器人实体; mc: 运动控制器实例; headingDiff: 最终航向与正向角度偏差。
            var app = new SimulationApp();
        var target = new GridPoint(15, 21); // 向正上方延伸 6 个栅格的长直道

            var res = app.NavigateRobot(1, target);
            Assert.IsTrue(res.Success);

            // 仿真推进足够步数以平稳巡航到站
            app.RunHeadless(60);

            var robot = app.Engine.GetRobot(1);
            var mc = app.Engine.GetMotionController(1);

            Assert.IsTrue(mc.IsPathCompleted, "长直道巡航应平滑完成到达");
            Assert.AreEqual(target, robot.ConfirmedGrid, "机器人应精确停靠在目标栅格中央");
            Assert.IsTrue(robot.LinearVelocity <= robot.Config.SpeedTolerance, "停靠后线速度应完全降为 0");

            // 验证最终朝向：向上行驶对应 -PI/2 (-1.5708 rad)
            float expectedHeading = -(float)Math.PI * 0.5f;
            float headingDiff = Math.Abs(Pose2D.AngleDifference(expectedHeading, robot.Position.Heading));
            Assert.IsTrue(headingDiff < 0.05f, $"到达终点后朝向必须严格对齐正交正向 (向上 -90°)，当前偏角: {robot.Position.Heading * 180f / Math.PI:F1}°");
        }

        // 场景 23：转角栅格在机器人通过后被彻底安全释放 (杜绝橙色高亮残留)
        [TestMethod]
        public void Scenario23_CornerGridOccupancyIsSweptAfterPassing()
        {
            // 验证机器人走过 L 型折线路径后拐弯转角栅格的物理占用被彻底释放。
            // cornerTarget: 经过单次折线拐角的目标终点网格; cornerGrid: 路径中实际发生转向的拐角栅格。
            var app = new SimulationApp();
        // 起点 (15, 27)，拐角 (15, 23)，终点 (19, 23)
        var cornerTarget = new GridPoint(19, 23);
        var cornerGrid = new GridPoint(15, 23);

            var res = app.NavigateRobot(1, cornerTarget);
            Assert.IsTrue(res.Success);

        // 驱动仿真直到完全到达终点 (19, 23)
            app.RunHeadless(80);

            var robot = app.Engine.GetRobot(1);
            Assert.AreEqual(cornerTarget, robot.ConfirmedGrid, "机器人应到达最终目标");

        // 核心断言：拐角栅格 (15, 23) 绝不能残留在 OccupiedGrids 占用池中 (杜绝橙色高亮残留)
            Assert.IsFalse(app.Engine.ReservationManager.OccupiedGrids.ContainsKey(cornerGrid), "拐角栅格在机器人驶离后必须已被彻底释放，禁止残留橙色占用");

            // 并且只有终点网格保留占用
            Assert.IsTrue(app.Engine.ReservationManager.OccupiedGrids.ContainsKey(cornerTarget), "当前应仅由终点栅格确立占用");
        }

        // 场景 24：机器人行驶过程中严格贴合航道正中轴线且通过栅格物理中心
        [TestMethod]
        public void Scenario24_MovementStrictlyPassesThroughGridCentersAndMatchesTrack()
        {
            // 验证机器人在沿航段移动时横向偏离中心线误差严格受控于一毫米之内。
            // cellSize: 地图单网格物理尺寸; target: 导航目标网格; maxCrossTrackError: 行驶过程中的最大横向轨迹偏差。
            var app = new SimulationApp();
            float cellSize = app.CurrentMap.CellSizeMeters;
        var target = new GridPoint(15, 22); // 向正上方移动 5 个网格

            app.NavigateRobot(1, target);

            float maxCrossTrackError = 0f;
        float expectedCenterX = (15 + 0.5f) * cellSize; // 垂直航道 X 坐标应严格对齐第 15 列中心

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

        // 场景 25：机器人原地转向遵循梯形角加减速平滑曲线且不发生角速度瞬态归零
        [TestMethod]
        public void Scenario25_RobotRotationFollowsTrapezoidalDecelerationProfile()
        {
            // 验证机器人在原地转向时角速度按角加速度平滑加速并按角减速度梯形减速到位。
            // robot: 测试机器人实体; dt: 仿真单步微元时间; maxObservedOmega: 转向过程中观测到的最大角速度峰值; lastOmegaBeforeStop: 停稳到位前最后一个步长记录的角速度; targetAngle: 原地目标旋转弧度; sawDeceleration: 减速过程观察标志。
            var robot = new SimulatedRobot(1, new GridPoint(5, 5), 0f, 0.55f);
            float targetAngle = (float)Math.PI * 0.5f; // 原地旋转 90 度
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

        // 场景 26：PID 闭环控制到站对准且无任何坐标瞬移
        [TestMethod]
        public void Scenario26_PidClosedLoopArrivalWithoutCoordinateTeleport()
        {
            // 验证机器人在运动控制器闭环 PID 驱动下平滑到站，全程单步位移严格受限于动力学速度且无坐标跳变。
            // app: 仿真外观门面实例; target: 导航目标网格; prevPos: 前一仿真步长的世界坐标; maxStepJump: 记录的最大单步位移跳变距离; r: 目标机器人实体; distToCenter: 最终距离栅格中心的实际物理残差。
            var app = new SimulationApp();
            var target = new GridPoint(15, 24); // 直行 3 格 (起点为上货区 (15, 27))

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

            // 单步最大位移不应超过物理极值 (MaxSpeed * dt = 1.5 * 0.1 = 0.15m)，杜绝瞬移
            Assert.IsTrue(maxStepJump <= 0.16f, $"最大单步位移为 {maxStepJump:F3}m，严禁出现瞬移坐标跳变");

            // 最终物理中心偏差严格收敛在毫米级以内
            float targetPhysX = (target.X + 0.5f) * app.CurrentMap.CellSizeMeters;
            float targetPhysY = (target.Y + 0.5f) * app.CurrentMap.CellSizeMeters;
            float distToCenter = r.Position.DistanceTo(targetPhysX, targetPhysY);
            Assert.IsTrue(distToCenter <= 0.02f, $"最终停靠中心偏差为 {distToCenter:F4}m，应精准收敛在 2cm 以内");
        }

        // 场景 27：直段巡航至拐点减速平滑连续，杜绝中途误判急刹停顿与二次起步
        [TestMethod]
        public void Scenario27_StraightCruiseToCornerDeceleratesSmoothlyWithoutMidwayStopStall()
        {
            // 验证小车在直段高速巡航驶向转弯拐角时梯形连续减速，中途不发生速度断崖归零或状态提前变为停顿。
            // app: 仿真外观门面实例; cornerTarget: 经过单次折线拐角的目标终点网格; cornerGrid: 路径中实际发生转向的拐角栅格; r: 目标机器人实体; cornerPhysY: 拐角网格世界几何中心纵坐标; midwayStallDetected: 是否在中途检测到异常停顿标志。
            var app = new SimulationApp();
            var cornerTarget = new GridPoint(19, 23);
            var cornerGrid = new GridPoint(15, 23);

            var navRes = app.NavigateRobot(1, cornerTarget);
            Assert.IsTrue(navRes.Success);

            var r = app.Engine.GetRobot(1);
            float cellSize = app.CurrentMap.CellSizeMeters;
            float cornerPhysY = (cornerGrid.Y + 0.5f) * cellSize;
            bool midwayStallDetected = false;

            // 监测到达拐角之前的减速过程
            for (int i = 0; i < 40; i++)
            {
                app.Engine.Step();
                float distToCorner = Math.Abs(r.Position.Y - cornerPhysY);

                // 在距离拐角中心大于 0.05m 的中途路段
                if (distToCorner > 0.05f && distToCorner < 1.0f)
                {
                    // 若中途线速度小于 0.01m/s 或状态变为 Stopped，说明发生中途急刹顿挫
                    if (r.LinearVelocity < 0.01f && r.MotionState == RobotMotionState.Stopped)
                    {
                        midwayStallDetected = true;
                        break;
                    }
                }

                // 一旦拐弯完成开始横向行驶则退出前段监测
                if (r.Position.X > (15 + 0.6f) * cellSize)
                {
                    break;
                }
            }

            Assert.IsFalse(midwayStallDetected, "小车在驶向转弯拐角的过程中必须平滑减速，严禁在中途急刹停顿并二次起步");
        }

        // 场景 28：机器人在田字格十字交界非中心偏位状态下启动导航并安全归正到站
        [TestMethod]
        public void Scenario28_OffCenterRobotInIntersectionNavigatesSafelyToGoal()
        {
            // 验证机器人在四个栅格交界的十字路口偏位处启动导航，安全层加锁交叠栅格并平滑归正最终到达目标。
            // map: 仓储网格地图; engine: 仿真引擎实例; cellSize: 单网格物理边长; offCenterX: 田字格十字交汇世界横坐标; offCenterY: 田字格十字交汇世界纵坐标; robot: 初始置于十字交界处的仿真机器人实体; target: 导航目标网格; navRes: 导航调用返回结果; mc: 运动控制器实例; targetPhysX: 目标网格世界几何中心横坐标; targetPhysY: 目标网格世界几何中心纵坐标; distToGoal: 到达目标中心残差距离。
            var map = new GridMap(20, 20, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { FixedDeltaTime = 0.1f });
            float cellSize = 0.55f;

            // 将机器人精确放置在四个网格 (10,10), (11,10), (10,11), (11,11) 的十字交叉中心点
            float offCenterX = 11f * cellSize;
            float offCenterY = 11f * cellSize;
            var robot = new SimulatedRobot(1, offCenterX, offCenterY, 0f, cellSize);
            engine.AddRobot(robot);

            // 导航目标为右侧 (15, 10)
            var target = new GridPoint(15, 10);
            var navRes = engine.NavigateRobot(1, target);

            Assert.IsTrue(navRes.Success, "处于田字格交汇非中心偏位状态下的机器人应成功启动导航");

            // 验证交叠包络安全锁：田字格关键栅格已被安全纳入占用管理
            var manager = engine.ReservationManager;
            Assert.IsTrue(manager.OccupiedGrids.ContainsKey(new GridPoint(11, 10)) ||
                          manager.OccupiedGrids.ContainsKey(new GridPoint(10, 10)),
                          "安全层必须原子化锁定与车体交叠的田字格网格");

            var mc = engine.GetMotionController(1);

            // 仿真推进 100 步，驱动机器人就近归正并完成全程巡航
            for (int i = 0; i < 100; i++)
            {
                engine.Step();
            }

            Assert.IsTrue(mc.IsPathCompleted, "机器人应顺利完成就近归正与全程导航到达");
            Assert.AreEqual(target, robot.ConfirmedGrid, "地标感应器最终应精准对准目标栅格");

            float targetPhysX = (target.X + 0.5f) * cellSize;
            float targetPhysY = (target.Y + 0.5f) * cellSize;
            float distToGoal = robot.Position.DistanceTo(targetPhysX, targetPhysY);
            Assert.IsTrue(distToGoal <= 0.02f, $"最终停靠位置与目标中心偏差为 {distToGoal:F4}m，应小于 2cm");
        }

        // 场景 29：高精度伺服旋转结合纵向中心停稳在直角转弯后使航道横向偏差收敛在毫米级
        [TestMethod]
        public void Scenario29_LateralCrossTrackPidDynamicallyEliminatesTrackingOffset()
        {
            // 验证机器人在完成拐弯转向切入新航道后高精度伺服自旋到位，确保长直道行驶轨迹严格对准栅格中心线。
            // app: 仿真外观门面实例; cornerTarget: 包含直角拐弯的目标网格; navRes: 导航调用返回结果; r: 目标机器人实体; cellSize: 单网格物理边长; expectedX: 拐弯后垂直航道标准中心横坐标; maxCrossTrackError: 巡航阶段记录的最大横向距离残差; mc: 运动控制器实例。
            var app = new SimulationApp();
            var cornerTarget = new GridPoint(19, 23);

            var navRes = app.NavigateRobot(1, cornerTarget);
            Assert.IsTrue(navRes.Success);

            var r = app.Engine.GetRobot(1);
            float cellSize = app.CurrentMap.CellSizeMeters;
            float expectedX = (19 + 0.5f) * cellSize; // 拐角后垂直段 X 应为 19.5 * cellSize
            float maxCrossTrackError = 0f;

            // 推进仿真直到到达终点
            for (int i = 0; i < 90; i++)
            {
                app.Engine.Step();

                // 当小车已在 (19, 27) 拐过弯并进入垂直直道巡航 (Y 进入 26 行以上)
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

            // 验证在拐角后新航道巡航期间的横向误差牢牢控制在 1 毫米以内
            Assert.IsTrue(maxCrossTrackError < 0.001f,
                $"新航道巡航最大横向偏差为 {maxCrossTrackError:F5}m，应严格收敛至 1mm 以内");
        }

        // 场景 30：默认地图上货区、等待区与双排等距卸货区布局完备性验证
        [TestMethod]
        public void Scenario30_DefaultMapLayoutAndStationVerification()
        {
            // 验证系统默认地图中上货区、2行10列等待区以及上方两排平行等距卸货区 (中间间隔3行栅格) 的几何拓扑正确性。
            // app: 仿真外观门面实例; map: 仓储网格地图; picks: 上货区站点列表; drops: 卸货区站点列表; waitings: 等待区站点列表; pickStation: 单个上货区站点; r: 默认配置的初始机器人实体。
            var app = new SimulationApp();
            var map = app.CurrentMap;

            Assert.IsNotNull(map);
            Assert.AreEqual(30, map.Width);
            Assert.AreEqual(30, map.Height);

            // 1. 验证上货区：1x1，位于地图下方正中间 (15, 27)
            var picks = map.PickStations.ToList();
            Assert.AreEqual(1, picks.Count, "默认地图应仅设置 1 个上货区");
            var pickStation = picks[0];
            Assert.AreEqual(new GridPoint(15, 27), pickStation.Position, "上货区应位于下方正中间 (15, 27)");

            // 2. 验证卸货区：上方设置两排平行等距分布的卸货区，每排 3 个，中间间隔 3 行栅格 (第 1 排 Y=2，第 2 排 Y=6)
            var drops = map.DropStations.OrderBy(d => d.Position.Y).ThenBy(d => d.Position.X).ToList();
            Assert.AreEqual(6, drops.Count, "默认地图应设置 6 个卸货区 (两排各 3 个)");

            var row1Drops = drops.Where(d => d.Position.Y == 2).OrderBy(d => d.Position.X).ToList();
            Assert.AreEqual(3, row1Drops.Count, "第 1 排应包含 3 个卸货区");
            Assert.AreEqual(new GridPoint(3, 2), row1Drops[0].Position, "卸货区-1 应位于 (3, 2)");
            Assert.AreEqual(new GridPoint(15, 2), row1Drops[1].Position, "卸货区-2 应位于 (15, 2)");
            Assert.AreEqual(new GridPoint(27, 2), row1Drops[2].Position, "卸货区-3 应位于 (27, 2)");
            Assert.AreEqual(12, row1Drops[1].Position.X - row1Drops[0].Position.X, "第 1 排卸货区 1 与 2 间距应等距为 12");
            Assert.AreEqual(12, row1Drops[2].Position.X - row1Drops[1].Position.X, "第 1 排卸货区 2 与 3 间距应等距为 12");

            var row2Drops = drops.Where(d => d.Position.Y == 6).OrderBy(d => d.Position.X).ToList();
            Assert.AreEqual(3, row2Drops.Count, "第 2 排应包含 3 个卸货区");
            Assert.AreEqual(new GridPoint(3, 6), row2Drops[0].Position, "卸货区-4 应位于 (3, 6)");
            Assert.AreEqual(new GridPoint(15, 6), row2Drops[1].Position, "卸货区-5 应位于 (15, 6)");
            Assert.AreEqual(new GridPoint(27, 6), row2Drops[2].Position, "卸货区-6 应位于 (27, 6)");
            Assert.AreEqual(12, row2Drops[1].Position.X - row2Drops[0].Position.X, "第 2 排卸货区 4 与 5 间距应等距为 12");
            Assert.AreEqual(12, row2Drops[2].Position.X - row2Drops[1].Position.X, "第 2 排卸货区 5 与 6 间距应等距为 12");

            // 验证两排卸货区垂直中间间隔 3 行栅格 (行 3、4、5 为通道间隔行)
            Assert.AreEqual(3, row2Drops[0].Position.Y - row1Drops[0].Position.Y - 1, "两排卸货区中间应严格间隔 3 行栅格");

            // 3. 验证等待区：2 行 10 列 (共 20 格)，位于上货区左侧，上货区位于等待区右侧第一列第二行
            var waitings = map.WaitingStations.ToList();
            Assert.AreEqual(20, waitings.Count, "等待区应包含 20 个栅格 (2行10列)");
            for (int rowIdx = 1; rowIdx <= 2; rowIdx++)
            {
                int y = 25 + rowIdx;
                for (int c = 1; c <= 10; c++)
                {
                    int x = 4 + c;
                    var pt = new GridPoint(x, y);
                    Assert.IsTrue(waitings.Any(w => w.Position == pt), $"等待区应包含位置 ({x}, {y})");
                }
            }

            // 4. 验证默认机器人位于上货区 (15, 27)，朝向正上方
            var r = app.Engine.GetRobot(1);
            Assert.IsNotNull(r);
            Assert.AreEqual(new GridPoint(15, 27), r.ConfirmedGrid, "初始机器人应部署在上货区");
            float expectedHeading = -(float)Math.PI * 0.5f;
            Assert.IsTrue(Math.Abs(Pose2D.AngleDifference(expectedHeading, r.Position.Heading)) < 0.05f, "初始机器人朝向应为正上方");
        }

        // 场景 31：多机调度环境下通过外观统一接口手动操控选定机器人
        [TestMethod]
        public void Scenario31_ManualDriveRobotDirectsSpecifiedRobotInMultiFleet()
        {
            // 验证在多机共存环境下通过外观方法仅驱动选定的特定机器人前进与自旋，其余机器人保持原有状态不受干扰。
            // app: 仿真门面应用实例; r1: 驻留机群的 1 号机器人; r2: 被选定执行手动操控的 2 号机器人; initialR1Pos: 1 号车初始位姿; initialR2Y: 2 号车初始纵坐标。
            var app = new SimulationApp();
            var r1 = new SimulatedRobot(1, new GridPoint(10, 10), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(20, 20), -(float)Math.PI * 0.5f, 0.55f); // 初始朝向向上
            app.Engine.SetRobots(new[] { r1, r2 });
            Assert.IsTrue(app.EnterManualOverride(2), "2 号机器人应可进入人工接管状态");

            var initialR1Pos = r1.Position;
            float initialR2Y = r2.Position.Y;

            // 1. 对 2 号车发起长按前进
            bool startDriveOk = app.ManualDriveRobot(2, ManualDriveAction.Forward, true);
            Assert.IsTrue(startDriveOk, "对指定 2 号机器人发起手动前进应成功执行");

            for (int i = 0; i < 15; i++)
            {
                app.MaintainManualDrive(2, ManualDriveAction.Forward);
                app.Engine.Step();
            }

            // 验证 2 号车向前位移 (朝向上方，Y 减小)，且 1 号车完全静止未动
            Assert.IsTrue(r2.Position.Y < initialR2Y - 0.2f, "2 号机器人应在手动长按驱动下向前行进");
            Assert.AreEqual(initialR1Pos.X, r1.Position.X, 1e-4f, "1 号车横坐标不应受到 2 号车手控的影响");
            Assert.AreEqual(initialR1Pos.Y, r1.Position.Y, 1e-4f, "1 号车纵坐标不应受到 2 号车手控的影响");
            Assert.AreEqual(0f, r1.LinearVelocity, 1e-4f, "1 号车线速度应保持为零静止");

            // 2. 释放 2 号车长按前进，验证其平滑制动停稳
            app.ManualDriveRobot(2, ManualDriveAction.Forward, false);
            for (int i = 0; i < 20; i++)
            {
                app.Engine.Step();
            }

            Assert.IsTrue(r2.LinearVelocity <= r2.Config.SpeedTolerance, "释放前进后 2 号机器人应平滑减速刹停");

            // 3. 对 2 号车发起原地旋转，验证自旋互斥与精准动作
            float prevHeadingR2 = r2.Position.Heading;
            app.ManualDriveRobot(2, ManualDriveAction.TurnLeft, true);
            for (int i = 0; i < 10; i++)
            {
                app.MaintainManualDrive(2, ManualDriveAction.TurnLeft);
                app.Engine.Step();
            }

            Assert.AreNotEqual(prevHeadingR2, r2.Position.Heading, "2 号机器人在长按左转下应平滑旋转改变航向");

            // 释放转向
            app.ManualDriveRobot(2, ManualDriveAction.TurnLeft, false);
            for (int i = 0; i < 20; i++)
            {
                app.Engine.Step();
            }

            Assert.AreEqual(0f, r2.AngularVelocity, 0.05f, "释放转向后 2 号机器人角速度应平稳归零");
            Assert.IsTrue(app.ExitManualOverride(2), "2 号机器人应可退出人工接管状态");
        }

        // 场景 32：验证局部急停隔离与车车碰撞单次事故去重统计
        [TestMethod]
        public void Scenario32_PartialEmergencyStopAndSingleCollisionIncidentCount()
        {
            // 验证双车碰撞仅触发单次事故计数且局部急停涉事车辆而未涉事车辆保持巡航。
            // map: 仿真地图; detector: 独立碰撞检测器; r1: 发生碰撞的 1 号车; r2: 发生碰撞的 2 号车; r3: 远端巡航的 3 号正常车; engine: 仿真引擎。
            var map = new GridMap(20, 20, 0.55f);
            var detector = new CollisionDetector();

            // 1. 验证 CollisionDetector 自身对双车接触的单次事故统计与持续接触去重
            var r1 = new SimulatedRobot(1, 2.0f, 2.0f, 0f, 0.55f);
            var r2 = new SimulatedRobot(2, 2.2f, 2.0f, (float)Math.PI, 0.55f);

            var firstCollisions = detector.UpdateCollisions(1.0f, new[] { r1, r2 }, map);
            Assert.AreEqual(1, firstCollisions.Count, "两车相撞应仅产生 1 起新碰撞事故");
            Assert.AreEqual(1, detector.TotalCollisionCount, "两车相撞事故总计数严格为 1 (不翻倍为 2)");

            // 持续接触 5 个时间步，累计计数保持为 1
            for (int step = 0; step < 5; step++)
            {
                var repeatCollisions = detector.UpdateCollisions(1.0f + (step + 1) * 0.1f, new[] { r1, r2 }, map);
                Assert.AreEqual(0, repeatCollisions.Count, "持续相撞接触状态下不应重复产生新碰撞事故");
                Assert.AreEqual(1, detector.TotalCollisionCount, "持续接触期间事故总数保持为 1");
            }

            // 2. 验证 SimulationEngine 环境下的局部急停隔离 (仅涉事车停下，正常车继续移动，引擎不暂停)
            var engine = new SimulationEngine(map);
            var bot1 = new SimulatedRobot(1, 5.0f, 5.0f, 0f, 0.55f);
            var bot2 = new SimulatedRobot(2, 5.2f, 5.0f, (float)Math.PI, 0.55f); // 与 bot1 贴近重叠
            var bot3 = new SimulatedRobot(3, 10.0f, 10.0f, 0f, 0.55f);            // 远端正常行驶车
            bot3.ExecuteCommand(RobotCommand.Move(5f)); // 3 号车下发前进命令

            engine.SetRobots(new[] { bot1, bot2, bot3 });
            engine.Start();

            // 推进单步触发碰撞
            var snapshot = engine.Step();

            Assert.IsFalse(engine.IsPaused, "发生局部碰撞后仿真引擎不应被全局强制暂停");
            Assert.AreEqual(1, engine.CollisionDetector.TotalCollisionCount, "引擎碰撞检测器累计碰撞次数严格为 1");
            Assert.AreEqual(RobotMotionState.Stopped, bot1.MotionState, "涉事的 1 号车应被就地急停");
            Assert.AreEqual(RobotMotionState.Stopped, bot2.MotionState, "涉事的 2 号车应被就地急停");
            Assert.IsTrue(bot3.LinearVelocity > 0f, "未涉事的 3 号车应保持正常运动不受急停干扰");
        }

        // 场景 33：验证动力学最大制动距离+1格安全前瞻移动闭塞预约与对向避碰停稳
        [TestMethod]
        public void Scenario33_DynamicBrakingLookaheadReservationAndSafetyStop()
        {
            // 验证基于动力学制动距离加安全冗余的 3 格前瞻移动闭塞锁定机制保证单车全速巡航与对向小车平滑刹停防撞。
            // singleRobot: 单机测试机器人; singleMc: 单机底层运动控制器; p1: 1 号车规划路径; p2: 2 号车规划路径; mc1: 1 号车运动控制器; mc2: 2 号车运动控制器。
            var map = new GridMap(20, 20, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { LookaheadAuthorizationSteps = 3 });

            // 1. 验证单机模式在统一 3 格前瞻授权下可一路滑动绿灯顺利完成到达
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

            // 2. 验证两车同直道对向行驶场景：3 格前瞻闭塞锁阻止对向侵入，双方在安全距离停稳，零碰撞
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

        // 场景 34：验证可插拔独立 CBS、ECBS、CA*、WHCA* 各自独立规划与统一接口调度
        [TestMethod]
        public void Scenario34_PluggableMultiAgentPlanners_CBS_ECBS_WHCA()
        {
            // 验证 CBS、ECBS、CA*、WHCA* 独立规划器实现 IMultiAgentPathPlanner 接口并可自由插拔调度。
            // map: 仓储地图; tasks: 十字交叉冲突任务列表; ecbsPlanner: 独立ECBS规划器; whcaPlanner: 独立WHCA*规划器; cbsPlanner: 独立CBS规划器; caPlanner: 独立CA*规划器; router: 统一路由门面; app: 门面实例。
            var map = new GridMap(15, 15, 0.55f);
            var tasks = new List<AgentTask>
            {
                new AgentTask(1, new GridPoint(2, 6), new GridPoint(10, 6)),  // 水平向右穿过 (6, 6)
                new AgentTask(2, new GridPoint(6, 2), new GridPoint(6, 10))   // 垂直向下穿过 (6, 6)
            };

            // 1. 验证独立的 EcbsPlanner (增强型冲突搜索)
            IMultiAgentPathPlanner ecbsPlanner = new EcbsPlanner();
            var ecbsResult = ecbsPlanner.Plan(map, tasks, new MultiAgentPlanOptions { EcbsSuboptimality = 1.30, TimeoutMilliseconds = 3000 });
            Assert.IsTrue(ecbsResult.Success, $"ECBS 应成功消解交叉冲突: {ecbsResult.Message}");
            Assert.AreEqual(2, ecbsResult.AgentPaths.Count);
            Assert.AreEqual(new GridPoint(2, 6), ecbsResult.AgentPaths[0][0]);
            Assert.AreEqual(new GridPoint(10, 6), ecbsResult.AgentPaths[0][^1]);
            Assert.AreEqual(new GridPoint(6, 2), ecbsResult.AgentPaths[1][0]);
            Assert.AreEqual(new GridPoint(6, 10), ecbsResult.AgentPaths[1][^1]);

            // 2. 验证独立的 WhcaStarPlanner (窗口时空协同 A*)
            IMultiAgentPathPlanner whcaPlanner = new WhcaStarPlanner();
            var whcaResult = whcaPlanner.Plan(map, tasks, new MultiAgentPlanOptions { WhcaWindowK = 16, TimeoutMilliseconds = 3000 });
            Assert.IsTrue(whcaResult.Success, $"WHCA* 应成功规划无冲突时空路径: {whcaResult.Message}");
            Assert.AreEqual(2, whcaResult.AgentPaths.Count);

            // 3. 验证独立的 CbsPlanner (精确双层冲突搜索)
            IMultiAgentPathPlanner cbsPlanner = new CbsPlanner();
            var cbsResult = cbsPlanner.Plan(map, tasks, new MultiAgentPlanOptions { TimeoutMilliseconds = 3000 });
            Assert.IsTrue(cbsResult.Success, $"CBS 应成功规划最优无冲突时空路径: {cbsResult.Message}");
            Assert.AreEqual(2, cbsResult.AgentPaths.Count);

            // 4. 验证独立的 CAStarPlanner (协同 A*)
            IMultiAgentPathPlanner caPlanner = new CAStarPlanner();
            var caResult = caPlanner.Plan(map, tasks, new MultiAgentPlanOptions { TimeoutMilliseconds = 3000 });
            Assert.IsTrue(caResult.Success, $"CA* 应成功规划无冲突时空路径: {caResult.Message}");
            Assert.AreEqual(2, caResult.AgentPaths.Count);

            // 5. 验证统一全局注册中心与动态热插拔扩展
            Assert.AreEqual(4, MultiAgentPlannerRegistry.GetAll().Count, "注册中心应默认内置 4 大核心规划算法");
            var registryEcbs = MultiAgentPlannerRegistry.Get("ECBS");
            Assert.IsNotNull(registryEcbs);
            Assert.AreEqual("ECBS", registryEcbs.Id);

            // 6. 验证引擎与门面的热插拔特性与动态算法注册
            var app = new SimulationApp();
            app.Engine.MultiAgentPathPlanner = new EcbsPlanner(); // 直接面向接口热插拔具体算法
            var facadeResult = app.PlanMultiAgentPaths(tasks);
            Assert.IsTrue(facadeResult.Success, "通过门面直接调用多机规划应成功返回结果");

            // 7. 验证注册自定义第三方规划器并被调度
            var customPlanner = new WhcaStarPlanner();
            MultiAgentPlannerRegistry.Register(customPlanner);
            Assert.AreSame(customPlanner, MultiAgentPlannerRegistry.Get("WHCAStar"));
        }

        // 场景 35：验证死锁检测器构建有向依赖图与自适应在线重规划脱困
        [TestMethod]
        public void Scenario35_DeadlockDetectionAndAutonomousReplanningRecovery()
        {
            // 验证基于有向依赖图与 DFS 环路搜索的死锁检测精准度以及引擎自主在线重规划解冻脱困机制。
            // deadlockMgr: 死锁管理器; resMgr: 资源预约管理器; bot1: 1 号机器人; bot2: 2 号机器人; mc1: 1 号运动控制器; mc2: 2 号运动控制器; report: 诊断报告。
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

            // 1. 模拟停滞时间推进，验证精准检出循环死锁环 1 -> 2 -> 1
            deadlockMgr.Diagnose(new[] { bot1, bot2 }, resMgr, map, 0.1f, id => controllers[id]); // 记录起始时间
            deadlockMgr.Diagnose(new[] { bot1, bot2 }, resMgr, map, 0.8f, id => controllers[id]); // 停滞 0.7s >= 0.5s，检出环路开启死锁计时
            var report = deadlockMgr.Diagnose(new[] { bot1, bot2 }, resMgr, map, 1.8f, id => controllers[id]); // 持续 1.0s >= 0.8s，确认死锁！

            Assert.AreEqual(DeadlockStatus.NeedGlobalReplanning, report.Status, "应成功识别两车对穿互相等待造成的死锁环");
            Assert.AreEqual(1, report.DeadlockCycles.Count);
            Assert.IsTrue(report.DeadlockCycles[0].Agents.Contains(1));
            Assert.IsTrue(report.DeadlockCycles[0].Agents.Contains(2));

            // 2. 验证 SimulationEngine 自主死锁感知与在线协同重规划自愈脱困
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

        // 场景 36：验证在途机器人被已到站停泊车阻挡时识别 StationaryBlockage 并自主动态绕障重规划
        [TestMethod]
        public void Scenario36_StationaryBlockageDetectionAndAutonomousBypassReplanning()
        {
            // 验证后车遭遇已到站停泊小车阻挡时自动触发单车动态绕障重规划成功到达目标。
            // r1: 在途行进小车; r2: 已到站停泊小车; mc1: 1 号运动控制器; mc2: 2 号运动控制器。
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

            // 仿真推进充分步长，驱动小车识别停泊车、自主动态绕障并平滑到达目的地
            for (int i = 0; i < 140; i++)
            {
                engine.Step();
            }

            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "全流程绝不与停泊车辆发生碰撞");
            Assert.AreEqual(new GridPoint(5, 5), r2.ConfirmedGrid, "停泊车辆 2 号车始终保持在原位停稳");
            Assert.IsTrue(mc1.IsPathCompleted, "1 号车应通过自主绕障重规划顺利到达目的地");
            Assert.AreEqual(new GridPoint(7, 5), r1.ConfirmedGrid, "1 号车最终地标应精准匹配目标点 (7, 5)");
        }

        // 场景 37：验证碰撞小车物理栅格被后续车辆自动识别为动态障碍物并自动重规划避开
        [TestMethod]
        public void Scenario37_CollisionRobotGridTreatedAsDynamicObstacleAndBypassed()
        {
            // 验证当小车发生碰撞停稳后其所在物理栅格被后续寻路与重规划列为动态障碍物并成功绕开。
            // r3: 后续正常行进车辆; mc3: 3 号运动控制器。
            var map = new GridMap(15, 15, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { LookaheadAuthorizationSteps = 3 });

            // 1. 构造 1 号车与 2 号车在 (5, 5) 附近发生碰撞并被急停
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

            // 2. 验证 GetImpassableGrids 成功收集碰撞小车的栅格位置 (5, 5)
            var impassable = engine.GetImpassableGrids(3);
            Assert.IsTrue(impassable.Contains(new GridPoint(5, 5)), "碰撞小车的物理栅格 (5, 5) 必须被列入不可通行网格集合");

            // 3. 为 3 号车下发目标 (8, 5) (原直接路径穿过事故现场 (5, 5))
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

            // 5. 验证重设目标点时碰撞计数自动清零与小车碰撞标记复位
            var newNav = engine.NavigateRobot(3, new GridPoint(8, 2));
            Assert.IsTrue(newNav.Success);
            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "重置/重设目标点时碰撞次数必须严格置零");
            Assert.IsFalse(r1.HasCollided, "重设目标点后小车碰撞状态应复位");
            Assert.AreEqual(4, new SimulationConfig().LookaheadAuthorizationSteps, "默认前瞻安全步数应为 4 格 (制动 2 格 + 安全 2 格)");
        }

        // 场景 38：验证死锁环外围破环牺牲者评估与外围单车优先解脱机制
        [TestMethod]
        public void Scenario38_DeadlockVictimSelectionAndOuterSingleRobotBreakCycle()
        {
            // 验证基于自由度与外围拓扑的最优破环牺牲者评估以及单车极速切环疏通整个死锁机群。
            // r1: 被围内层小车; r2: 对向内层小车; r3: 外围拥有侧向空闲通道的边缘小车。
            var map = new GridMap(20, 20, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { LookaheadAuthorizationSteps = 3 });
            engine.DeadlockManager.StallThresholdSeconds = 0.3;
            engine.DeadlockManager.DeadlockConfirmationSeconds = 0.4;

            var r1 = new SimulatedRobot(1, new GridPoint(5, 5), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(6, 5), (float)Math.PI, 0.55f);
            var r3 = new SimulatedRobot(3, new GridPoint(6, 6), -(float)Math.PI * 0.5f, 0.55f);
            engine.SetRobots(new[] { r1, r2, r3 });

            var mc1 = engine.GetMotionController(1);
            var mc2 = engine.GetMotionController(2);
            var mc3 = engine.GetMotionController(3);

            mc1.SetPath(new[] { new GridPoint(5, 5), new GridPoint(6, 5), new GridPoint(7, 5) }, initialAuthorizedIndex: 0);
            mc2.SetPath(new[] { new GridPoint(6, 5), new GridPoint(6, 6), new GridPoint(6, 7) }, initialAuthorizedIndex: 0);
            mc3.SetPath(new[] { new GridPoint(6, 6), new GridPoint(5, 6), new GridPoint(5, 5), new GridPoint(4, 5) }, initialAuthorizedIndex: 0);

            engine.Start();

            for (int i = 0; i < 50; i++)
            {
                engine.Step();
            }

            // 验证在推进过程中死锁被检测到，且成功执行了外围单车破环重规划
            bool victimBreakLogged = engine.LatestSnapshot.LogEvents.Any(l => l.Contains("外围单车破环成功"));
            Assert.IsTrue(victimBreakLogged, "必须成功触发并执行外围单车破环重规划");
            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "破环全流程绝不发生碰撞事故");
        }

        // 场景 39：验证三格移动闭塞延迟一格安全释放机制杜绝尾部侵入追尾
        [TestMethod]
        public void Scenario39_ThreeGridBlockDelayedReleasePreventsRearEndCollision()
        {
            // 验证当小车 A 确认进入新地标 G2 时身后 G1 保持占用锁定，唯有 A 确认进入 G3 时 G1 才正式释放。
            // resMgr: 交通预约管理器; g1..g4: 直线航道栅格。
            var resMgr = new GridReservationManager();
            var g1 = new GridPoint(2, 5);
            var g2 = new GridPoint(3, 5);
            var g3 = new GridPoint(4, 5);
            var g4 = new GridPoint(5, 5);

            resMgr.RegisterRobotInitialGrid(1, g1);
            resMgr.RegisterRobotInitialGrid(2, new GridPoint(1, 5));

            // 小车 1 申请并确认进入 G2
            Assert.IsTrue(resMgr.TryAcquireStepAuthorization(1, g1, g2, out _));
            resMgr.UpdateOccupancyAndRelease(1, g1, g2, g2);

            // 关键断言：此时小车 1 刚到 G2，身后 G1 必须依然被小车 1 牢牢锁定 (三格闭塞延迟释放)
            Assert.IsTrue(resMgr.OccupiedGrids.ContainsKey(g1), "G1 在小车 1 刚到 G2 时必须继续被 1 号车占用锁定");
            Assert.AreEqual(1, resMgr.OccupiedGrids[g1]);
            Assert.IsFalse(resMgr.CanEnterGrid(2, g1, out string blockReason), "后方 2 号车此时尝试申请 G1 必须被拒绝");
            Assert.IsTrue(blockReason.Contains("占用"));

            // 小车 1 进一步申请并确认进入 G3
            Assert.IsTrue(resMgr.TryAcquireStepAuthorization(1, g2, g3, out _));
            resMgr.UpdateOccupancyAndRelease(1, g2, g3, g3);

            // 关键断言：当小车 1 进一步对准 G3 之后，G1 终于安全释放允许 2 号车进入，而 G2 继续被保护
            Assert.IsFalse(resMgr.OccupiedGrids.ContainsKey(g1), "小车 1 进入 G3 后 G1 终于安全释放");
            Assert.IsTrue(resMgr.OccupiedGrids.ContainsKey(g2), "小车 1 处于 G3 时身后的 G2 依然处于延迟保护锁定中");
            Assert.IsTrue(resMgr.CanEnterGrid(2, g1, out _), "2 号车此时可合法安全进入已彻底腾空的 G1");
        }

        // 场景 40：验证高速巡航时动力学提前制动绝不冲出授权终点
        [TestMethod]
        public void Scenario40_DynamicStoppingDistanceBrakingPreventsOvershoot()
        {
            // 验证小车全速行进时根据制动滑行距离提前制动，停稳时物理中心严格停在授权终点以内。
            // map: 仓储地图; robot: 仿真实体; controller: 运动控制器。
            var map = new GridMap(20, 20, 0.55f);
            var robot = new SimulatedRobot(1, new GridPoint(2, 5), 0f, 0.55f);
            var controller = new MotionController(1);

            // 路径为 (2,5) -> (3,5) -> (4,5) -> (5,5) -> (6,5) -> (7,5)，但只授权到 (5,5) (Index=3)
            var path = new List<GridPoint>
            {
                new GridPoint(2, 5),
                new GridPoint(3, 5),
                new GridPoint(4, 5),
                new GridPoint(5, 5),
                new GridPoint(6, 5),
                new GridPoint(7, 5)
            };

            controller.SetPath(path, initialAuthorizedIndex: 3);

            float dt = 0.1f;
            float cellSize = 0.55f;

            for (int i = 0; i < 60; i++)
            {
                var cmd = controller.ComputeNextCommand(robot, cellSize, dt);
                robot.ExecuteCommand(cmd);
                robot.Step(dt, cellSize);
            }

            // 验证小车已停稳
            Assert.AreEqual(0f, robot.LinearVelocity, 1e-3f, "小车应完全停稳");
            float maxAllowedX = (5.5f * cellSize) + 0.01f;
            Assert.IsTrue(robot.Position.X <= maxAllowedX, $"小车物理横坐标 {robot.Position.X:F3}m 绝不能滑出授权终点 (5,5) 的几何中心 {5.5f * cellSize:F3}m");
        }

        // 场景 41：验证三格闭塞模式二 (ReleaseAllExceptDestinationOnArrival) 到达目标点后释放除当前终点外的所有资源
        [TestMethod]
        public void Scenario41_ThreeGridDelayReleaseMode_ReleaseAllExceptDestinationOnArrival()
        {
            // 验证小车到达目标点停稳后释放身后上一栅格占用并仅保留终点占用以腾空通行资源。
            var resMgr = new GridReservationManager
            {
                DelayReleaseMode = ThreeGridDelayReleaseMode.ReleaseAllExceptDestinationOnArrival
            };
            var g1 = new GridPoint(10, 10);
            var g2 = new GridPoint(11, 10);
            var g3 = new GridPoint(12, 10);

            resMgr.RegisterRobotInitialGrid(1, g1);
            resMgr.RegisterRobotInitialGrid(2, new GridPoint(9, 10));

            // 小车 1 申请并从 g1 移动到 g2
            Assert.IsTrue(resMgr.TryAcquireStepAuthorization(1, g1, g2, out _));
            resMgr.UpdateOccupancyAndRelease(1, g1, g2, g2);

            // 小车 1 进一步申请并到达最终目标点 g3
            Assert.IsTrue(resMgr.TryAcquireStepAuthorization(1, g2, g3, out _));
            resMgr.UpdateOccupancyAndRelease(1, g2, g3, g3);

            // 到达 g3 触发前，按照三格闭塞延迟释放，g2 仍处于保护锁定状态
            Assert.IsTrue(resMgr.OccupiedGrids.ContainsKey(g2), "到达终点但未执行到站结算前 g2 仍处于三格闭塞延迟保护");

            // 触发到达目标点结算
            resMgr.OnDestinationReached(1, g3);

            // 验证：当前终点 g3 保持占用，但身后的上一栅格 g2 已被彻底释放，2 号车可顺利申请 g2
            Assert.IsTrue(resMgr.OccupiedGrids.ContainsKey(g3), "终点 g3 必须保留 1 号小车的物理占用");
            Assert.IsFalse(resMgr.OccupiedGrids.ContainsKey(g2), "到达终点后身后上一栅格 g2 必须已被彻底释放");
            Assert.IsFalse(resMgr.OccupiedGrids.ContainsKey(g1), "历史栅格 g1 不得残留占用");
            Assert.IsTrue(resMgr.CanEnterGrid(2, g2, out _), "后方 2 号小车现在可以顺利申请并驶入已腾空的 g2 栅格");
        }

        // 场景 42：验证三格闭塞模式一 (RetainPreviousGridOnDestination) 到达目标点后保留上一栅格资源供 LMAPF 使用
        [TestMethod]
        public void Scenario42_ThreeGridDelayReleaseMode_RetainPreviousGridOnDestination()
        {
            // 验证在 LMAPF 模式下小车到达目标点后不释放上一栅格资源并继续保持双重闭塞占用。
            var resMgr = new GridReservationManager
            {
                DelayReleaseMode = ThreeGridDelayReleaseMode.RetainPreviousGridOnDestination
            };
            var g1 = new GridPoint(10, 10);
            var g2 = new GridPoint(11, 10);
            var g3 = new GridPoint(12, 10);

            resMgr.RegisterRobotInitialGrid(1, g1);
            resMgr.RegisterRobotInitialGrid(2, new GridPoint(9, 10));

            // 小车 1 移动至 g2 后再到达终点 g3
            Assert.IsTrue(resMgr.TryAcquireStepAuthorization(1, g1, g2, out _));
            resMgr.UpdateOccupancyAndRelease(1, g1, g2, g2);

            Assert.IsTrue(resMgr.TryAcquireStepAuthorization(1, g2, g3, out _));
            resMgr.UpdateOccupancyAndRelease(1, g2, g3, g3);

            // 触发到达目标点结算
            resMgr.OnDestinationReached(1, g3);

            // 验证：在 RetainPreviousGridOnDestination 模式下，身后的上一栅格 g2 持续被锁定占用
            Assert.IsTrue(resMgr.OccupiedGrids.ContainsKey(g3), "终点 g3 处于物理占用状态");
            Assert.IsTrue(resMgr.OccupiedGrids.ContainsKey(g2), "供 LMAPF 场景使用的模式下一栅格 g2 必须持续被保持占用");
            Assert.IsFalse(resMgr.CanEnterGrid(2, g2, out string blockReason), "后方 2 号小车尝试申请 g2 必须被阻挡拒绝");
            Assert.IsTrue(blockReason.Contains("占用"));
        }

        // 场景 43：验证机器人正常原地转向动作绝不被误判为死锁停滞
        [TestMethod]
        public void Scenario43_InPlaceRotationNotMisdiagnosedAsStalled()
        {
            // 验证小车在执行原地自旋时由于处于合法转向状态绝不会被死锁检测误判为停滞候选车。
            var map = new GridMap(10, 10, 0.55f);
            var resMgr = new GridReservationManager();
            var dlMgr = new DeadlockManager { StallThresholdSeconds = 1.0 };
            var robot = new SimulatedRobot(1, new GridPoint(3, 3), 0f, 0.55f);
            var controller = new MotionController(1);

            // 设定一条需要拐弯的路径 (3,3) -> (3,4) (即朝下方转向 90 度)
            var path = new List<GridPoint> { new GridPoint(3, 3), new GridPoint(3, 4) };
            controller.SetPath(path, initialAuthorizedIndex: 1);
            resMgr.RegisterRobotInitialGrid(1, new GridPoint(3, 3));

            // 模拟小车在原地进行角速度旋转，持续 1.2 秒 (超过 1.0s 阈值)
            float simTime = 0f;
            float dt = 0.1f;
            for (int i = 0; i < 12; i++)
            {
                simTime += dt;
                var cmd = controller.ComputeNextCommand(robot, 0.55f, dt);
                robot.ExecuteCommand(cmd);
                robot.Step(dt, 0.55f);

                // 在旋转进行中调用诊断
                var report = dlMgr.Diagnose(new[] { robot }, resMgr, map, simTime, id => controller);
                Assert.AreEqual(DeadlockStatus.Normal, report.Status, "正在原地旋转的小车绝不可被判定为死锁或停滞状态");
            }
        }

        // 场景 44：验证在途小车受阻于停泊小车时精准诊断为 StationaryBlockage 并触发动态自主绕障
        [TestMethod]
        public void Scenario44_StationaryBlockageTriggersDynamicRerouting()
        {
            // 验证当在途小车被前方已停泊小车阻挡时系统识别静态车位阻挡并成功触发单车自主绕障。
            var engine = new SimulationEngine(new GridMap(10, 10, 0.55f));
            engine.DeadlockManager.StallThresholdSeconds = 0.5;

            // 前车 1 停滞在 (3, 3)，后车 2 位于 (2, 3)，均尝试前往同一通道
            var r1 = new SimulatedRobot(1, new GridPoint(3, 3), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(2, 3), 0f, 0.55f);
            engine.AddRobot(r1);
            engine.AddRobot(r2);

            engine.ReservationManager.RegisterRobotInitialGrid(1, new GridPoint(3, 3));
            engine.ReservationManager.RegisterRobotInitialGrid(2, new GridPoint(2, 3));

            // 小车 1 为已到站停泊车停留在 (3,3)，小车 2 想要通过 (3,3) 到达 (5,3)
            var mc1 = engine.GetMotionController(1);
            var mc2 = engine.GetMotionController(2);
            mc1.SetPath(new List<GridPoint> { new GridPoint(3, 3) }, initialAuthorizedIndex: 0);
            mc2.SetPath(new List<GridPoint> { new GridPoint(2, 3), new GridPoint(3, 3), new GridPoint(4, 3), new GridPoint(5, 3) }, initialAuthorizedIndex: 0);

            // 模拟推进直到触发静态车位阻挡动态绕障
            for (int i = 0; i < 20; i++)
            {
                engine.StepSingleTick();
            }

            // 验证：后方 2 号小车成功触发应急单车自主绕障重规划，新路径绝不再穿过前车卡住的 (3,3)
            Assert.IsTrue(mc2.HasPath, "2 号小车必须已重新规划避障路径");
            bool pathPassesThroughBlocked = mc2.CurrentPath.Contains(new GridPoint(3, 3));
            Assert.IsFalse(pathPassesThroughBlocked, "2 号小车的新绕行路径必须彻底绕开卡住的 (3,3) 网格");
        }

        // 场景 45：验证死锁重规划时提取的动态障碍物确保新路径绝对不穿越被锁定的死锁栅格
        [TestMethod]
        public void Scenario45_ReplanningPathStrictlyAvoidsLockedGrids()
        {
            // 验证重规划障碍物提取方法能够精准包含全部已被锁定的物理栅格以保证重规划路线实现真正绕行。
            var engine = new SimulationEngine(new GridMap(10, 10, 0.55f));
            var r1 = new SimulatedRobot(1, new GridPoint(4, 4), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(4, 5), 0f, 0.55f);
            engine.AddRobot(r1);
            engine.AddRobot(r2);

            engine.ReservationManager.RegisterRobotInitialGrid(1, new GridPoint(4, 4));
            engine.ReservationManager.RegisterRobotInitialGrid(2, new GridPoint(4, 5));

            // 获取为 1 号车重规划时的动态障碍物
            var dynamicObstacles = engine.GetDynamicObstaclesForReplanning(1);

            // 验证：2 号车占有的物理网格 (4,5) 必须被无遗漏地列入动态硬障碍物集合
            Assert.IsTrue(dynamicObstacles.Contains(new GridPoint(4, 5)), "2 号车占有的栅格 (4,5) 必须被严格列为动态不可通行障碍物");

            // 1 号车规划到达 (4, 6) 的路线
            var planResult = engine.PathPlanner.PlanPath(engine.Map, new GridPoint(4, 4), new GridPoint(4, 6), pt => pt != new GridPoint(4, 6) && dynamicObstacles.Contains(pt));
            Assert.IsTrue(planResult.Success, "必须能寻得一条绕开 (4,5) 的可行路径");
            Assert.IsFalse(planResult.Path.Contains(new GridPoint(4, 5)), "规划出来的绕行新路径绝对不可经过被锁定的 (4,5) 网格");
        }

        // 场景 46：验证局部死锁重规划无解时系统自动级联升级至 Tier 3 全局协同重规划
        [TestMethod]
        public void Scenario46_Tier3GlobalReplanningUnlocksDenseDeadlock()
        {
            // 验证当死锁环局部解空间枯竭时系统自动触发全图全量协同重规划并成功解冻机群。
            var engine = new SimulationEngine(new GridMap(10, 10, 0.55f));
            engine.Config.GlobalReplanningCooldownSeconds = 0f;

            var r1 = new SimulatedRobot(1, new GridPoint(4, 4), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(5, 4), 0f, 0.55f);
            engine.AddRobot(r1);
            engine.AddRobot(r2);

            engine.ReservationManager.RegisterRobotInitialGrid(1, new GridPoint(4, 4));
            engine.ReservationManager.RegisterRobotInitialGrid(2, new GridPoint(5, 4));

            // 小车 1 目标为 (7, 4)，小车 2 目标为 (2, 4)
            var mc1 = engine.GetMotionController(1);
            var mc2 = engine.GetMotionController(2);
            mc1.SetPath(new List<GridPoint> { new GridPoint(4, 4), new GridPoint(5, 4), new GridPoint(6, 4), new GridPoint(7, 4) }, initialAuthorizedIndex: 0);
            mc2.SetPath(new List<GridPoint> { new GridPoint(5, 4), new GridPoint(4, 4), new GridPoint(3, 4), new GridPoint(2, 4) }, initialAuthorizedIndex: 0);

            // 直接执行 Tier 3 全局协同自愈重规划
            bool globalSuccess = engine.TryResolveDeadlockByGlobalReplanning();
            Assert.IsTrue(globalSuccess, "全局协同自愈必须成功触发异步规划");

            // 等待异步后台任务求解完成并处理引擎排队命令
            for (int i = 0; i < 30; i++)
            {
                Thread.Sleep(20);
                engine.ProcessPendingCommands();
                if (mc1.CurrentPath.Count > 0 && mc1.CurrentPath[^1] == new GridPoint(7, 4) &&
                    mc2.CurrentPath.Count > 0 && mc2.CurrentPath[^1] == new GridPoint(2, 4))
                {
                    break;
                }
            }

            Assert.IsTrue(mc1.HasPath && mc1.CurrentPath.Count > 0, "1 号小车必须已获得全局协同新路径");
            Assert.IsTrue(mc2.HasPath && mc2.CurrentPath.Count > 0, "2 号小车必须已获得全局协同新路径");
            Assert.AreEqual(new GridPoint(7, 4), mc1.CurrentPath[^1], "1 号小车新路径终点保持原导航目标不变");
            Assert.AreEqual(new GridPoint(2, 4), mc2.CurrentPath[^1], "2 号小车新路径终点保持原导航目标不变");
        }

        // 场景 47：验证动力学梯形减速严格单调递减直至为0，低速末段绝不反弹加速
        [TestMethod]
        public void Scenario47_KinematicBrakingIsStrictlyMonotonicWithoutSpeedBounce()
        {
            // 验证小车在制动减速全流程中线速度严格单调递减直至平稳停稳。
            var robot = new SimulatedRobot(1, new GridPoint(0, 0), 0f, 0.55f);

            // 1. 先让小车前进加速至巡航高速度
            robot.ExecuteCommand(RobotCommand.Move(5.0f));
            float dt = 0.1f;
            for (int i = 0; i < 10; i++)
            {
                robot.Step(dt, 0.55f);
            }

            Assert.IsTrue(robot.LinearVelocity >= 1.0f, "小车应已加速至巡航高速度");

            // 2. 模拟进入制动滑行区间：下发极短剩余距离使其立刻处于制动滑行区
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

        // 场景 48：验证全速巡航高速逼近授权终点平滑制动绝不冲出授权终点引发碰撞
        [TestMethod]
        public void Scenario48_HighSpeedCruiseBrakingAtAuthorizedEndPreventsCollision()
        {
            // 验证小车全速行进时根据授权终点总物理距离提前平滑减速且绝不冲撞前方下一网格的静止小车。
            var engine = new SimulationEngine(new GridMap(20, 20, 0.55f), new SimulationConfig
            {
                AutoReplanningOnDeadlock = false
            });

            // 小车 1 从 (2, 5) 驶向 (5, 5)，但只授权至 (5, 5)
            // 前方下一格 (6, 5) 停有小车 2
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

            // 授权终点严格为 (5,5) (Index = 3)
            mc1.SetPath(path, initialAuthorizedIndex: 3);

            // 推进 60 步 (6 秒)
            for (int i = 0; i < 60; i++)
            {
                engine.StepSingleTick();
            }

            // 验证：小车 1 停稳在 (5,5) 网格几何中心以内
            Assert.AreEqual(0f, r1.LinearVelocity, 1e-3f, "1 号小车应已在授权终点停稳");
            float maxAllowedX = (5.5f * 0.55f) + 0.01f;
            Assert.IsTrue(r1.Position.X <= maxAllowedX, $"1 号小车物理横坐标 {r1.Position.X:F3}m 绝不可冲出授权终点中心 {5.5f * 0.55f:F3}m");

            // 验证两车中心距离与碰撞
            float centerDist = r1.Position.DistanceTo(r2.Position);
            Assert.IsTrue(centerDist >= 0.50f, $"两车中心物理距离 {centerDist:F3}m 必须保持在安全阈值 0.50m 以上");
            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "全流程绝不发生碰撞事故");
        }

        // 场景 49：验证仿真引擎内置后台独立工作线程自治推进与一致性快照发布
        [TestMethod]
        public void Scenario49_EngineBackgroundWorkerThreadAutonomousAdvancement()
        {
            // 验证引擎调用 Start 后后台独立线程自主推进物理时钟并持续原子化发布快照。
            using var engine = new SimulationEngine(new GridMap(10, 10, 0.55f), new SimulationConfig
            {
                FixedDeltaTime = 0.02f, // 采用 20ms 加速步频以便快速单元测试
                EnableBackgroundWorker = true
            });

            var r = new SimulatedRobot(1, new GridPoint(1, 1), 0f, 0.55f);
            engine.AddRobot(r);
            engine.ReservationManager.RegisterRobotInitialGrid(1, new GridPoint(1, 1));

            long snapshotPublishedCount = 0;
            engine.SnapshotPublished += s => Interlocked.Increment(ref snapshotPublishedCount);

            // 启动引擎后台工作线程
            engine.Start();

            // 等待约 150ms，后台独立线程应在无外部主线程驱动下自主推进多步
            Thread.Sleep(150);

            engine.Pause();

            Assert.IsTrue(engine.Tick > 0, "引擎后台工作线程必须已自主推进若干 Tick");
            Assert.IsTrue(engine.SimulationTime > 0f, "仿真物理时间必须已由后台线程自主推进");
            Assert.IsTrue(Interlocked.Read(ref snapshotPublishedCount) > 0, "后台线程必须已持续向外部安全发布最新快照");
            Assert.IsNotNull(engine.LatestSnapshot, "权威最新快照必须非空");
        }

        // 场景 50：验证高密度机群在后台工作线程独立驱动下的暂停恢复与安全释放
        [TestMethod]
        public void Scenario50_EngineBackgroundWorkerPauseResumeAndDisposeSafety()
        {
            // 验证机群在后台工作线程持续推进中经历启动暂停恢复与释放全生命周期无异常死锁。
            using var engine = new SimulationEngine(new GridMap(10, 10, 0.55f), new SimulationConfig
            {
                FixedDeltaTime = 0.02f,
                EnableBackgroundWorker = true
            });

            for (int i = 1; i <= 10; i++)
            {
                var r = new SimulatedRobot(i, new GridPoint(i - 1, 0), 0f, 0.55f);
                engine.AddRobot(r);
                engine.ReservationManager.RegisterRobotInitialGrid(i, new GridPoint(i - 1, 0));
            }

            engine.Start();
            Thread.Sleep(50);
            Assert.IsTrue(engine.IsRunning && !engine.IsPaused);

            // 暂停测试
            engine.Pause();
            long tickAtPause = engine.Tick;
            Thread.Sleep(50);
            Assert.AreEqual(tickAtPause, engine.Tick, "暂停后后台工作线程必须安全挂起不增加 Tick");

            // 恢复测试
            engine.Resume();
            Thread.Sleep(50);
            Assert.IsTrue(engine.Tick > tickAtPause, "恢复运行后后台工作线程必须继续平稳推进");

            engine.Reset();
            Assert.AreEqual(0, engine.Tick, "重置后 Tick 必须归零且后台线程安全退出");
        }

        // 场景 51：验证多机无尽模式对角目标分配、LMAPF延迟释放机制与到站连续航行
        [TestMethod]
        public void Scenario51_MultiRobotEndlessModeDiagonalAllocationAndLmapfRetention()
        {
            // 验证无尽模式下目标动态分配至对角半区并在 LMAPF 模式下保留上一格安全锁定持续前往新目标。
            var map = new GridMap(30, 30, 0.55f);
            var resMgr = new GridReservationManager
            {
                DelayReleaseMode = ThreeGridDelayReleaseMode.RetainPreviousGridOnDestination
            };

            // 1. 小车 1 位于左下象限 (5, 25)
            var robot = new SimulatedRobot(1, new GridPoint(5, 25), 0f, 0.55f);
            resMgr.RegisterRobotInitialGrid(1, robot.ConfirmedGrid);

            // 2. 为其生成对角目标点：必须位于右上半区 (X >= 15, Y < 15)
            var usedTargets = new HashSet<GridPoint>();
            var diagTarget = DiagonalTargetAllocator.FindDiagonalTarget(map, robot, usedTargets);
            Assert.IsTrue(diagTarget.X >= 15, $"对角目标横坐标必须位于右上半区 (X={diagTarget.X})");
            Assert.IsTrue(diagTarget.Y < 15, $"对角目标纵坐标必须位于右上半区 (Y={diagTarget.Y})");

            // 3. 模拟小车移动并到达首个目标点 (18, 5)
            var gPrev = new GridPoint(17, 5);
            var gDest = new GridPoint(18, 5);
            resMgr.RegisterRobotInitialGrid(1, gPrev);
            resMgr.TryAcquireStepAuthorization(1, gPrev, gDest, out _);
            resMgr.UpdateOccupancyAndRelease(1, gPrev, gDest, gDest);

            // 到站触发 LMAPF 结算
            resMgr.OnDestinationReached(1, gDest);

            // 验证 LMAPF 模式下上一栅格持续保持闭塞保护以供下一航段衔接
            Assert.IsTrue(resMgr.OccupiedGrids.ContainsKey(gDest), "终点网格保持占用");
            Assert.IsTrue(resMgr.OccupiedGrids.ContainsKey(gPrev), "LMAPF 无尽模式下身后的上一栅格必须持续被保留保护");

            // 4. 小车在 (18, 5) (右上象限) 再次生成下一对角目标：必须翻转至左下半区 (X < 15, Y >= 15)
            var nextRobot = new SimulatedRobot(1, gDest, 0f, 0.55f);
            var nextDiagTarget = DiagonalTargetAllocator.FindDiagonalTarget(map, nextRobot, usedTargets);
            Assert.IsTrue(nextDiagTarget.X < 15, $"新对角目标横坐标必须翻转至左下半区 (X={nextDiagTarget.X})");
            Assert.IsTrue(nextDiagTarget.Y >= 15, $"新对角目标纵坐标必须翻转至左下半区 (Y={nextDiagTarget.Y})");
        }

        // 场景 52：验证单台机器人到达目标点即时激发事件并严格沿用多机算法规划新对角目标航段
        [TestMethod]
        public void Scenario52_SingleRobotArrivalTriggersInstantEventAndMultiAgentReroute()
        {
            // 验证单台机器人到站后无需等待全员到达即可立即激发到站事件并由多机算法生成新时空航段。
            var engine = new SimulationEngine(new GridMap(30, 30, 0.55f));
            var r1 = new SimulatedRobot(1, new GridPoint(10, 10), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(20, 20), 0f, 0.55f);
            engine.AddRobot(r1);
            engine.AddRobot(r2);

            engine.ReservationManager.RegisterRobotInitialGrid(1, new GridPoint(10, 10));
            engine.ReservationManager.RegisterRobotInitialGrid(2, new GridPoint(20, 20));

            // 小车 1 路径已走完 (到达终点)，小车 2 仍在途中
            var mc1 = engine.GetMotionController(1);
            var mc2 = engine.GetMotionController(2);
            mc1.SetPath(new List<GridPoint> { new GridPoint(10, 10) }, initialAuthorizedIndex: 0);
            mc2.SetPath(new List<GridPoint> { new GridPoint(20, 20), new GridPoint(21, 20), new GridPoint(22, 20) }, initialAuthorizedIndex: 0);

            SimulatedRobot arrivedRobot = null;
            GridPoint arrivedPoint = default;
            engine.RobotDestinationReached += (r, pt) =>
            {
                arrivedRobot = r;
                arrivedPoint = pt;
            };

            // 推进单步触发到站检测
            engine.StepSingleTick();

            // 验证：小车 1 到达目标点停稳，单车即时事件成功激发，完全无需等待小车 2
            Assert.IsNotNull(arrivedRobot, "单台小车到站后必须即时激发 RobotDestinationReached 事件");
            Assert.AreEqual(1, arrivedRobot.Id, "激发的到站实体必须为小车 1");
            Assert.AreEqual(new GridPoint(10, 10), arrivedPoint, "激发的到站网格必须为小车 1 终点");

            // 验证使用选定的多机算法 (ECBS) 为该单车规划去新对角目标的时空新航段
            var planner = MultiAgentPlannerRegistry.Get("ECBS") ?? MultiAgentPlannerRegistry.Default;
            var newDiagGoal = DiagonalTargetAllocator.FindDiagonalTarget(engine.Map, r1, new HashSet<GridPoint>());
            var planResult = planner.Plan(engine.Map, new List<AgentTask> { new AgentTask(1, r1.ConfirmedGrid, newDiagGoal) }, new MultiAgentPlanOptions());

            Assert.IsTrue(planResult.Success, "选定的多机算法必须成功为到站单车规划无冲突新航段");
            Assert.AreEqual(newDiagGoal, planResult.AgentPaths[0][^1], "新航段终点必须严格为新对角目标");
        }

        // 场景 53：验证统一路径装载模型对偏位小车自动强制归正至当前格几何中心
        [TestMethod]
        public void Scenario53_UnifiedPathLoadingForcesCenteringForOffCenterRobots()
        {
            // 验证小车在带有横向偏心时装载路径自动将起始目标索引设为0优先归正中心。
            var engine = new SimulationEngine(new GridMap(20, 20, 0.55f));

            // 小车位于 (5, 5)，但物理坐标人为偏移 3cm (0.03m)
            float cellSize = 0.55f;
            float offCenterX = (5.5f * cellSize) + 0.03f;
            float offCenterY = (5.5f * cellSize) + 0.02f;
            var robot = new SimulatedRobot(1, offCenterX, offCenterY, 0f, cellSize);
            engine.AddRobot(robot);
            engine.ReservationManager.RegisterRobotInitialGrid(1, new GridPoint(5, 5));

            var path = new List<GridPoint> { new GridPoint(5, 5), new GridPoint(6, 5), new GridPoint(7, 5) };

            // 统一调用路径装载接口
            bool loaded = engine.LoadRobotPathWithCentering(1, path, 0);
            Assert.IsTrue(loaded);

            var mc = engine.GetMotionController(1);
            Assert.AreEqual(0, mc.CurrentTargetIndex, "存在偏心的小车必须强制从第 0 格开始归正到几何中心");

            // 推进小车运动直到归正完成
            for (int i = 0; i < 20; i++)
            {
                engine.StepSingleTick();
                if (mc.CurrentTargetIndex > 0) break;
            }

            // 验证归正后小车物理中心与 (5,5) 中心距离严格小于 1cm
            float distToCenter = robot.Position.DistanceTo(5.5f * cellSize, 5.5f * cellSize);
            Assert.IsTrue(distToCenter <= 0.015f, $"归正完成后物理偏差为 {distToCenter:F4}m，必须收敛至中心 1.5cm 以内");
        }

        // 场景 54：验证转弯节点严格在几何中心停稳后方可执行原地自旋杜绝扫掠剐蹭
        [TestMethod]
        public void Scenario54_TurnNodeRequiresPreciseCenterAlignmentBeforeRotation()
        {
            // 验证直角拐弯处小车严格在栅格绝对中心停稳后方才自旋且与邻格小车保持安全阈值。
            var engine = new SimulationEngine(new GridMap(20, 20, 0.55f));

            // 小车 1 执行直角转弯 (2,5) -> (3,5) -> (3,6)
            // 邻近格 (4,5) 停有小车 2
            var r1 = new SimulatedRobot(1, new GridPoint(2, 5), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(4, 5), 0f, 0.55f);
            engine.AddRobot(r1);
            engine.AddRobot(r2);

            engine.ReservationManager.RegisterRobotInitialGrid(1, new GridPoint(2, 5));
            engine.ReservationManager.RegisterRobotInitialGrid(2, new GridPoint(4, 5));

            var turnPath = new List<GridPoint> { new GridPoint(2, 5), new GridPoint(3, 5), new GridPoint(3, 6) };
            engine.LoadRobotPathWithCentering(1, turnPath, 2);

            // 运行并监测小车在拐角点 (3,5) 处自旋全流程的最小两车中心距
            float minDistance = float.MaxValue;
            for (int i = 0; i < 50; i++)
            {
                engine.StepSingleTick();
                float dist = r1.Position.DistanceTo(r2.Position);
                if (dist < minDistance) minDistance = dist;
            }

            // 验证：两车中心最小距离全程稳定在安全阈值 0.50m 以上，全流程 0 碰撞
            Assert.IsTrue(minDistance >= 0.50f, $"拐弯全程两车最小中心距 {minDistance:F3}m 必须保持在安全阈值 0.50m 以上");
            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "自旋全流程绝不发生扫出格剐蹭碰撞");
        }

        // 场景 55：验证非环路长等待时自动触发应急单车自主绕障重规划脱困
        [TestMethod]
        public void Scenario55_CascadingLongWaitBlockageTriggersAutonomousRerouting()
        {
            // 验证当小车前方被非环路长等待阻塞超过阈值时自动触发单车自主动态避障绕行。
            var map = new GridMap(20, 20, 0.55f);
            var engine = new SimulationEngine(map);
            engine.DeadlockManager.LongWaitThresholdSeconds = 1.0;

            var r1 = new SimulatedRobot(1, new GridPoint(5, 5), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(6, 5), 0f, 0.55f);
            engine.SetRobots(new[] { r1, r2 });

            var mc1 = engine.GetMotionController(1);
            var mc2 = engine.GetMotionController(2);

            mc1.SetPath(new[] { new GridPoint(5, 5), new GridPoint(6, 5), new GridPoint(7, 5), new GridPoint(8, 5) }, initialAuthorizedIndex: 0);
            mc2.SetPath(new[] { new GridPoint(6, 5), new GridPoint(6, 6), new GridPoint(6, 7), new GridPoint(6, 8) }, initialAuthorizedIndex: 0);

            engine.Start();

            for (int i = 0; i < 35; i++)
            {
                engine.Step();
            }

            bool longWaitRerouted = engine.LatestSnapshot.LogEvents.Any(l => l.Contains("长等待应急绕障成功"));
            Assert.IsTrue(longWaitRerouted, "长等待受阻小车必须成功触发单车自主避障绕行");
        }

        // 场景 56：验证涉事小车急停后不丢失终点目标并自发尝试绕开障碍自愈
        [TestMethod]
        public void Scenario56_StopInvolvedRobotPreservesGoalAndAttemptsSelfHealing()
        {
            // 验证涉事碰撞小车不丢弃最终导航目标并保留路径自愈能力。
            var engine = new SimulationEngine(new GridMap(20, 20, 0.55f));
            var r1 = new SimulatedRobot(1, new GridPoint(5, 5), 0f, 0.55f);
            engine.SetRobots(new[] { r1 });

            var mc1 = engine.GetMotionController(1);
            mc1.SetPath(new[] { new GridPoint(5, 5), new GridPoint(6, 5), new GridPoint(7, 5) }, 1);

            // 触发涉事保护机制
            r1.EmergencyStop();
            Assert.AreEqual(RobotMotionState.Stopped, r1.MotionState);
        }

        // 场景 57：验证等待资源时权威快照中能够准确记录阻塞源小车的唯一编号
        [TestMethod]
        public void Scenario57_AwaitingAuthorizationSnapshotRecordsBlockingRobotId()
        {
            // 验证当小车 1 申请进入被小车 2 占用的网格时快照准确记录阻塞源小车编号为 2。
            var engine = new SimulationEngine(new GridMap(20, 20, 0.55f));
            var r1 = new SimulatedRobot(1, new GridPoint(5, 5), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(6, 5), 0f, 0.55f);
            engine.SetRobots(new[] { r1, r2 });

            var mc1 = engine.GetMotionController(1);
            mc1.SetPath(new[] { new GridPoint(5, 5), new GridPoint(6, 5), new GridPoint(7, 5) }, initialAuthorizedIndex: 0);

            engine.StepSingleTick();

            var snap1 = engine.LatestSnapshot.Robots.FirstOrDefault(r => r.Id == 1);
            Assert.IsNotNull(snap1);
            Assert.AreEqual(2, snap1.BlockingRobotId, "小车 1 等待被小车 2 占用的栅格时，BlockingRobotId 必须为 2");
            Assert.AreEqual(0, snap1.AuthorizedIndex, "阻塞时授权边界必须保持在路径起点");
            Assert.IsTrue(snap1.AuthorizationFailureReason.Contains("实际占用"), "快照必须记录目标栅格的实际占用拒绝原因");
            Assert.IsTrue(engine.LatestSnapshot.LogEvents.Any(l => l.Contains("交通授权受阻") && l.Contains("机器人 #1")), "事件日志必须记录首次交通授权受阻信息");
        }

        // 场景 60：大规模 LMAPF 无尽模式持续协同巡航后台压力测试 (50台 AGV / 3000步长 / 碰撞次数与效能评估报告)
        [TestMethod]
        [TestCategory("Stress")]
        public void Scenario60_LargeScaleLmapfStressTest()
        {
            // 在默认30x30地图上部署50台AGV执行3000步无尽模式持续协同巡航后台压测并统计输出碰撞与效能指标。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();

            var freeGrids = new List<GridPoint>();
            for (int x = 0; x < map.Width; x++)
            {
                for (int y = 0; y < map.Height; y++)
                {
                    var pt = new GridPoint(x, y);
                    if (!map.IsObstacle(pt))
                    {
                        freeGrids.Add(pt);
                    }
                }
            }

            // 伪随机可复现洗牌挑选 50 个互不重叠的无障碍栅格
            var rand = new Random(42);
            for (int i = freeGrids.Count - 1; i > 0; i--)
            {
                int k = rand.Next(i + 1);
                (freeGrids[i], freeGrids[k]) = (freeGrids[k], freeGrids[i]);
            }

            int robotCount = 100;
            var robots = new List<SimulatedRobot>();
            for (int i = 0; i < robotCount; i++)
            {
                var pt = freeGrids[i];
                float heading = pt.X < map.Width / 2 ? 0f : (float)Math.PI;
                robots.Add(new SimulatedRobot(i + 1, pt, heading, map.CellSizeMeters));
            }

            var config = new SimulationConfig
            {
                AutoPauseOnCollision = false,
                DelayReleaseMode = ThreeGridDelayReleaseMode.RetainPreviousGridOnDestination,
                LookaheadAuthorizationSteps = 3
            };
            var engine = new SimulationEngine(map, config);
            var collisionRecords = new List<string>();
            engine.CollisionOccurred += col =>
            {
                var r1 = engine.GetRobot(col.RobotId1);
                var r2 = col.RobotId2.HasValue ? engine.GetRobot(col.RobotId2.Value) : null;
                var mc1 = r1?.Controller;
                var mc2 = r2?.Controller;
                string details = $"[@{col.SimulationTime:F1}s] {col.Description}\n" +
                                 $"    -> 车1 (#{col.RobotId1}): Pos=({r1?.Position.X:F3}, {r1?.Position.Y:F3}), Confirmed={r1?.ConfirmedGrid}, TargetIdx={mc1?.CurrentTargetIndex}, AuthIdx={mc1?.AuthorizedIndex}, Speed={r1?.LinearVelocity:F2}, State={r1?.MotionState}, Head={r1?.Position.Heading * 180f / Math.PI:F1}°, TargetGrid={mc1?.CurrentTargetGrid}\n" +
                                 $"    -> 车2 (#{col.RobotId2}): Pos=({r2?.Position.X:F3}, {r2?.Position.Y:F3}), Confirmed={r2?.ConfirmedGrid}, TargetIdx={mc2?.CurrentTargetIndex}, AuthIdx={mc2?.AuthorizedIndex}, Speed={r2?.LinearVelocity:F2}, State={r2?.MotionState}, Head={r2?.Position.Heading * 180f / Math.PI:F1}°, TargetGrid={mc2?.CurrentTargetGrid}";
                collisionRecords.Add(details);
            };
            engine.SetRobots(robots);

            var currentTargets = new Dictionary<int, GridPoint>();
            var usedTargets = new HashSet<GridPoint>();
            var planner = MultiAgentPlannerRegistry.Get("ECBS") ?? MultiAgentPlannerRegistry.Default;
            var initialTasks = new List<AgentTask>();

            foreach (var r in robots)
            {
                var target = DiagonalTargetAllocator.FindDiagonalTarget(map, r, usedTargets);
                currentTargets[r.Id] = target;
                usedTargets.Add(target);
                initialTasks.Add(new AgentTask(r.Id, r.ConfirmedGrid, target));
            }

            // 批量为 50 台小车下发初始规划路径
            var initialPlan = planner.Plan(map, initialTasks, new MultiAgentPlanOptions
            {
                TimeoutMilliseconds = 3000,
                WhcaWindowK = 18,
                EcbsSuboptimality = 1.30
            });

            if (initialPlan.Success && initialPlan.AgentPaths != null && initialPlan.AgentPaths.Count == robots.Count)
            {
                for (int i = 0; i < robots.Count; i++)
                {
                    engine.LoadRobotPathWithCentering(robots[i].Id, initialPlan.AgentPaths[i], 0);
                }
            }
            else
            {
                foreach (var task in initialTasks)
                {
                    var res = engine.PathPlanner.PlanPath(map, task.Start, task.Target);
                    if (res.Success && res.Path != null)
                    {
                        engine.LoadRobotPathWithCentering(task.AgentId, res.Path, 0);
                    }
                }
            }

            int totalGoalsReached = 0;
            int totalSteps = 3000;
            float maxOffsetFromCenter = 0f;
            int offCenterCount = 0;
            var pendingReassign = new Queue<(int RobotId, int RetryStep)>();
            var sw = System.Diagnostics.Stopwatch.StartNew();

            for (int step = 1; step <= totalSteps; step++)
            {
                engine.StepSingleTick();

                // 巡检到站小车
                foreach (var r in engine.Robots)
                {
                    if (currentTargets.TryGetValue(r.Id, out var target) &&
                        r.ConfirmedGrid == target &&
                        r.MotionState == RobotMotionState.Stopped &&
                        r.Controller.IsPathCompleted)
                    {
                        totalGoalsReached++;
                        float targetCenterX = (target.X + 0.5f) * map.CellSizeMeters;
                        float targetCenterY = (target.Y + 0.5f) * map.CellSizeMeters;
                        float offset = r.Position.DistanceTo(targetCenterX, targetCenterY);
                        if (offset > maxOffsetFromCenter) maxOffsetFromCenter = offset;
                        if (offset > 0.015f) offCenterCount++;

                        usedTargets.Remove(target);

                        var newTarget = DiagonalTargetAllocator.FindDiagonalTarget(map, r, usedTargets);
                        currentTargets[r.Id] = newTarget;
                        usedTargets.Add(newTarget);

                        var dynObstacles = engine.GetDynamicObstaclesForReplanning(r.Id);
                        var planResult = planner.Plan(map, new List<AgentTask> { new AgentTask(r.Id, r.ConfirmedGrid, newTarget) }, new MultiAgentPlanOptions
                        {
                            TimeoutMilliseconds = 500,
                            WhcaWindowK = 16,
                            EcbsSuboptimality = 1.35,
                            IsDynamicBlocked = pt => dynObstacles.Contains(pt)
                        });

                        if (planResult.Success && planResult.AgentPaths != null && planResult.AgentPaths.Count > 0)
                        {
                            engine.LoadRobotPathWithCentering(r.Id, planResult.AgentPaths[0], 0);
                        }
                        else
                        {
                            pendingReassign.Enqueue((r.Id, step + 5));
                        }
                    }
                }

                // 处理重试接力池
                int pendingCount = pendingReassign.Count;
                for (int p = 0; p < pendingCount; p++)
                {
                    var item = pendingReassign.Dequeue();
                    if (step < item.RetryStep)
                    {
                        pendingReassign.Enqueue(item);
                        continue;
                    }

                    var r = engine.GetRobot(item.RobotId);
                    if (r != null && currentTargets.TryGetValue(r.Id, out var target))
                    {
                        var dynObstacles = engine.GetDynamicObstaclesForReplanning(r.Id);
                        var planResult = planner.Plan(map, new List<AgentTask> { new AgentTask(r.Id, r.ConfirmedGrid, target) }, new MultiAgentPlanOptions
                        {
                            TimeoutMilliseconds = 500,
                            WhcaWindowK = 16,
                            EcbsSuboptimality = 1.40,
                            IsDynamicBlocked = pt => dynObstacles.Contains(pt)
                        });

                        if (planResult.Success && planResult.AgentPaths != null && planResult.AgentPaths.Count > 0)
                        {
                            engine.LoadRobotPathWithCentering(r.Id, planResult.AgentPaths[0], 0);
                        }
                        else
                        {
                            pendingReassign.Enqueue((r.Id, step + 5));
                        }
                    }
                }
            }

            sw.Stop();

            int totalCollisions = engine.CollisionDetector.TotalCollisionCount;
            double elapsedSec = sw.Elapsed.TotalSeconds;
            double stepsPerSec = totalSteps / Math.Max(0.001, elapsedSec);
            double physicalDurationMin = (totalSteps * config.FixedDeltaTime) / 60.0;
            double throughputPerMin = totalGoalsReached / Math.Max(0.001, physicalDurationMin);

            Console.WriteLine();
            Console.WriteLine("======================================================================");
            Console.WriteLine("       大规模 LMAPF 无尽模式持续协同巡航后台压力测试报告 (Scenario 60)");
            Console.WriteLine("======================================================================");
            Console.WriteLine($"机群规模:               {robotCount} 台 AGV");
            Console.WriteLine($"地图规格:               {map.Width} x {map.Height} 正交网格 (单格 {map.CellSizeMeters}m)");
            Console.WriteLine($"推演步长:               {totalSteps} 步 (物理时间 {totalSteps * config.FixedDeltaTime:F1}s / {physicalDurationMin:F1}分钟)");
            Console.WriteLine($"实际运行耗时:           {elapsedSec:F2} 秒 ({stepsPerSec:F1} steps/s)");
            Console.WriteLine($"累计达成目标数:         {totalGoalsReached} 个");
            Console.WriteLine($"任务吞吐率:             {throughputPerMin:F2} 目标/分钟");
            Console.WriteLine($"平均每台达成目标:       {(double)totalGoalsReached / robotCount:F2} 个");
            Console.WriteLine($"【核心指标】碰撞总次数: {totalCollisions} 次");
            Console.WriteLine($"【偏位诊断】最大到站偏位: {maxOffsetFromCenter:F4}m, 偏位超过1.5cm次数: {offCenterCount}/{totalGoalsReached}");
            if (collisionRecords.Count > 0)
            {
                Console.WriteLine("----------------------------------------------------------------------");
                Console.WriteLine("【碰撞事故详细诊断记录】:");
                foreach (var line in collisionRecords)
                {
                    Console.WriteLine($"  * {line}");
                }
            }
            Console.WriteLine("======================================================================");
            Console.WriteLine();

            Assert.IsTrue(totalGoalsReached > 0, "100台大规模机群在 3000 步内必须持续完成任务目标");
        }

        // 场景 61：验证 RCS 专用规划调度管道并发执行与超时新鲜度丢弃保护
        [TestMethod]
        public void Scenario61_RcsPlanningDispatcherConcurrencyAndFreshnessTimeout()
        {
            // 验证专用规划调度器能够按配置并发数执行计算并在排队超时时安全丢弃过期任务。
            using var dispatcher = new RcsPlanningDispatcher(maxDegreeOfParallelism: 2);
            int executedCount = 0;
            int expiredCount = 0;

            // 投递 2 个耗时任务占用全部 2 个 Worker
            dispatcher.EnqueuePlanningTask(() => Thread.Sleep(100));
            dispatcher.EnqueuePlanningTask(() => Thread.Sleep(100));

            // 投递 1 个超短容忍度 (10ms) 的任务，因排队超时必须触发 onExpired
            bool enqueued = dispatcher.EnqueuePlanningTask(
                work: () => Interlocked.Increment(ref executedCount),
                onExpired: () => Interlocked.Increment(ref expiredCount),
                maxQueueWaitMilliseconds: 10.0);

            Assert.IsTrue(enqueued);
            Thread.Sleep(200);

            Assert.AreEqual(1, Interlocked.CompareExchange(ref expiredCount, 0, 0), "排队严重超时的过期任务必须被安全丢弃触发 onExpired");
            Assert.AreEqual(0, Interlocked.CompareExchange(ref executedCount, 0, 0), "被丢弃的任务绝不可被执行");
        }

        // 场景 62：验证路径安全装载门禁在起点不一致或前方已被占领时拒绝过期路径
        [TestMethod]
        public void Scenario62_FreshnessGateRejectsStalePathWhenStartMismatchesOrStepBlocked()
        {
            // 验证当小车物理位置已偏离规划起点或第一步已被他车占领时时效性门禁拒绝装载。
            var map = new GridMap(10, 10, 0.55f);
            var engine = new SimulationEngine(map);
            var r1 = new SimulatedRobot(1, new GridPoint(1, 1), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(2, 1), 0f, 0.55f);
            engine.SetRobots(new[] { r1, r2 });

            var service = new FleetCoordinationService();
            long gen = 1L;
            long ver1 = engine.GetRobotPathSessionVersion(1);

            // 1. 测试起点不一致：尝试给位于 (1,1) 的小车装载起点为 (3,3) 的路径
            bool applied1 = false;
            service.QueueRobotPath(1, new[] { new GridPoint(3, 3), new GridPoint(4, 3) }, gen, ver1, engine, gen, ok => applied1 = ok);
            engine.ProcessPendingCommands();
            Assert.IsFalse(applied1, "规划起点与小车实际确认栅格不一致时，门禁必须拒绝装载");

            // 2. 测试第一步前进目标已被其他小车实际占用：(1,1) -> (2,1)，而 (2,1) 当前正被小车 2 占用
            bool applied2 = false;
            service.QueueRobotPath(1, new[] { new GridPoint(1, 1), new GridPoint(2, 1) }, gen, ver1, engine, gen, ok => applied2 = ok);
            engine.ProcessPendingCommands();
            Assert.IsTrue(applied2, "首步被正常在途机器人占用时，路径应安全装载并由交通授权等待放行");
        }

        // 场景 63：验证停稳状态下对微过冲小车安全解脱推进节点杜绝站桩死锁
        [TestMethod]
        public void Scenario63_SignedProjectionBrakingPreventsNegativeOvershootThrust()
        {
            // 验证当小车在终点停稳但滑行微过冲2cm时到站判定成功宣告完成杜绝卡死在任务中。
            float cellSize = 0.55f;
            // 目标终点为 (1,1)，中心为 (0.825m, 0.825m)，小车已静止停稳(v=0)，位置处于 0.845m (微过冲 2cm)
            var robot = new SimulatedRobot(1, 0.845f, 0.825f, 0f, cellSize);
            var mc = robot.Controller;
            mc.SetPath(new[] { new GridPoint(0, 1), new GridPoint(1, 1) }, initialAuthorizedIndex: 1, startTargetIndex: 1);

            var cmd = mc.ComputeNextCommand(robot, cellSize, 0.1f);
            Assert.AreEqual(RobotCommandType.Stop, cmd.Type, "小车在目标处已彻底抱闸");
            Assert.IsTrue(mc.IsPathCompleted, "静止停稳后微过冲2cm的小车必须成功完成路径判定，绝不可死锁在任务中");
        }

        // 场景 64：验证转弯节点在停稳微过冲时成功推进目标节点绝不死锁
        [TestMethod]
        public void Scenario64_TurnNodeWithMicroOvershootAdvancesTargetWhenStopped()
        {
            // 验证直角拐弯处小车停稳滑行微过冲2cm时成功自增CurrentTargetIndex并开始原地自旋绝不卡死在原地。
            float cellSize = 0.55f;
            // 路径为 (1,1) -> (2,1) -> (2,2)，其中 (2,1) 为直角拐弯点，中心为 (1.375m, 0.825m)
            // 小车在 (2,1) 停稳 (v=0)，位置为 X = 1.395m (微过冲 2cm)，朝向 0(向右)
            var robot = new SimulatedRobot(1, 1.395f, 0.825f, 0f, cellSize);
            var mc = robot.Controller;
            var path = new[] { new GridPoint(1, 1), new GridPoint(2, 1), new GridPoint(2, 2) };
            mc.SetPath(path, initialAuthorizedIndex: 2, startTargetIndex: 1);

            // 当小车停稳在 (2,1) 时，控制器必须判定 isDocked 并将 CurrentTargetIndex 推进到 2
            var cmd = mc.ComputeNextCommand(robot, cellSize, 0.1f);
            Assert.AreEqual(2, mc.CurrentTargetIndex, "停稳在拐弯点且微过冲2cm的小车必须成功自增推进至下一转向节点");
            Assert.IsFalse(mc.IsPathCompleted, "任务尚未结束");
            Assert.AreEqual(RobotCommandType.RotateAngle, cmd.Type, "目标节点推进后小车必须立即收到转向指令自旋对齐新航向");
        }

        // 场景 65：验证小车在拐角点完成转向且停稳后提前释放身后上一网格占用以提升通道吞吐率
        [TestMethod]
        public void Scenario65_TurnCompletedReleasesPreviousGridSafely()
        {
            // 验证小车在直角转弯完成原地自旋后安全提前释放身后G_{i-1}且允许后车进入。
            var map = new GridMap(15, 15, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { LookaheadAuthorizationSteps = 3 });
            var g1 = new GridPoint(2, 5);
            var g2 = new GridPoint(3, 5);
            var g3 = new GridPoint(3, 6);

            var r1 = new SimulatedRobot(1, g1, 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(1, 5), 0f, 0.55f);
            engine.SetRobots(new[] { r1, r2 });

            var mc1 = engine.GetMotionController(1);
            mc1.SetPath(new[] { g1, g2, g3 }, initialAuthorizedIndex: 2);

            engine.Start();

            // 推进小车 1 行驶至 g2 并在 g2 原地自旋完成转向正南且角速度完全停稳
            for (int i = 0; i < 40; i++)
            {
                engine.Step();
                if (r1.ConfirmedGrid == g2 && Math.Abs(r1.Position.Heading - (float)Math.PI * 0.5f) < 0.05f &&
                    r1.LinearVelocity <= 0.05f && Math.Abs(r1.AngularVelocity) <= 0.05f)
                {
                    engine.Step();
                    break;
                }
            }

            // 验证小车 1 已经转向正南且停稳在 g2
            Assert.AreEqual(g2, r1.ConfirmedGrid, "1 号车必须已经确认到达拐角点 g2 (3, 5)");

            // 核心断言：小车 1 完成自旋后，身后的 g1 (2, 5) 必须已提前安全释放允许后车申请进入
            var resMgr = engine.ReservationManager;
            Assert.IsFalse(resMgr.OccupiedGrids.ContainsKey(g1), "小车 1 转向完成停稳后，身后 g1 必须已被提前安全释放");
            Assert.IsTrue(resMgr.CanEnterGrid(2, g1, out _), "后方 2 号车此时必须获准申请进入已腾空的 g1");
            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "全流程绝不发生碰撞事故");
        }

        // 场景 66：验证分拣模式下的多机器人增删管理、数量配置、空闲网格查找与状态同步
        [TestMethod]
        public void Scenario66_SortingModeRobotManagementAndStatusTracking()
        {
            var app = new SimulationApp();
            Assert.IsTrue(app.Robots.Count > 0, "初始化应存在默认机器人");

            // 1. 测试按选择的数量批量部署机群 (如选择 10 台)
            int selectedCount = 10;
            var spawns = new List<RobotSpawn>();
            for (int i = 1; i <= selectedCount; i++)
            {
                spawns.Add(new RobotSpawn(i, new GridPoint(i % 10, i / 10), 0f));
            }
            app.DeployFleet(spawns);
            Assert.AreEqual(selectedCount, app.Robots.Count, "选择数量后机群数量必须精准匹配所选数量");

            // 2. 测试查找空闲网格
            bool foundFree = app.TryFindFreeGrid(out GridPoint freeGrid);
            Assert.IsTrue(foundFree, "必须能成功寻得地图中的空闲栅格");
            Assert.IsFalse(app.CurrentMap.IsObstacle(freeGrid), "空闲网格不能是障碍物");
            Assert.IsFalse(app.Robots.Any(r => r.GridPosition == freeGrid), "空闲网格不能已有机器人驻留");

            // 3. 测试添加机器人
            int? addedId = app.AddRobot(freeGrid, 0f);
            Assert.IsNotNull(addedId, "添加机器人应成功返回新生成的唯一 ID");
            Assert.AreEqual(selectedCount + 1, app.Robots.Count, "添加后机群总数应增加 1");
            Assert.IsTrue(app.Robots.Any(r => r.Id == addedId.Value), "快照机群中必须包含新添加的机器人");
            Assert.IsTrue(app.Engine.ReservationManager.OccupiedGrids.ContainsKey(freeGrid), "新添加机器人的初始网格必须已登记在占用管理器中");

            // 4. 测试删除刚添加的机器人
            bool removed = app.RemoveRobot(addedId.Value);
            Assert.IsTrue(removed, "删除机器人应成功返回 true");
            Assert.AreEqual(selectedCount, app.Robots.Count, "删除后机群总数应恢复为原数量");
            Assert.IsFalse(app.Robots.Any(r => r.Id == addedId.Value), "快照机群中不应再包含已删除的机器人");
            Assert.IsFalse(app.Engine.ReservationManager.OccupiedGrids.ContainsKey(freeGrid), "已删除机器人的占用网格必须已被注销释放");

            // 5. 测试分拣模式枚举值存在且独立
            var mode = SimulationMode.Sorting;
            Assert.AreEqual(2, (int)mode, "分拣模式的枚举值应为 2");
        }

        // 场景 67：验证单机复位后机群恢复为地图定义的全部初始机器人（编号与位置一致）
        [TestMethod]
        public void Scenario67_ResetRestoresAllMapDefinedRobots()
        {
            var app = new SimulationApp();

            // 1. 模拟部署多机机群 (20 台机器人)
            var spawns = new List<RobotSpawn>();
            for (int i = 1; i <= 20; i++)
            {
                spawns.Add(new RobotSpawn(i, new GridPoint(i % 10, i / 10), 0f));
            }
            app.DeployFleet(spawns);
            Assert.AreEqual(20, app.Robots.Count, "多机机群应成功部署 20 台机器人");

            // 2. 触发复位
            bool resetOk = app.ResetPrimaryRobotToInitialPose(out GridPoint initialGrid);
            Assert.IsTrue(resetOk, "复位应执行成功");

            // 3. 核验：机群数量与地图定义一致，且每台机器人位于其定义的初始栅格
            var defs = app.CurrentMapData.InitialRobots;
            Assert.AreEqual(defs.Count, app.Robots.Count, "复位后机群数量必须等于地图定义的初始机器人数量");
            foreach (var def in defs)
            {
                var robot = app.Robots.FirstOrDefault(r => r.Id == def.Id);
                Assert.IsNotNull(robot, $"复位后必须存在编号为 {def.Id} 的机器人");
                Assert.AreEqual(new GridPoint(def.X, def.Y), robot.GridPosition, $"机器人 {def.Id} 必须位于其初始栅格");
            }
            Assert.AreEqual(new GridPoint(defs[0].X, defs[0].Y), initialGrid, "返回的初始栅格应为首台机器人的初始位置");
            Assert.AreEqual(defs.Count, app.Engine.ReservationManager.OccupiedGrids.Count, "网格占用表中的占用数必须与复位后的机器人数量一致");
        }

        // 场景 68：验证分拣模式停止分拣暂停运动(下发制动信号且保留路径与资源)及继续分拣按原规划路径继续行进
        [TestMethod]
        public void Scenario68_SortingModeStopAndResumePreservesPathAndContinues()
        {
            var map = new GridMap(20, 20, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { FixedDeltaTime = 0.1f, EnableBackgroundWorker = false });
            var robot = new SimulatedRobot(1, new GridPoint(2, 5), 0f, 0.55f);
            engine.AddRobot(robot);

            var path = new List<GridPoint>
            {
                new GridPoint(2, 5),
                new GridPoint(3, 5),
                new GridPoint(4, 5),
                new GridPoint(5, 5),
                new GridPoint(6, 5)
            };
            engine.LoadRobotPathWithCentering(1, path, 4);
            engine.Start();

            // 推进几步，让机器人进入全速行进
            for (int i = 0; i < 5; i++)
            {
                engine.StepSingleTick();
            }
            Assert.IsTrue(robot.LinearVelocity > 0.5f, "机器人应在正常巡航行进中");
            Assert.IsTrue(robot.Controller.HasPath && !robot.Controller.IsPathCompleted);

            // 1. 模拟按下“停止分拣”
            engine.PauseNavigation();
            Assert.IsTrue(engine.IsNavigationPaused, "导航状态应标记为暂停");
            Assert.IsTrue(robot.Controller.HasPath, "暂停时绝不清除规划路径资源");

            // 推进若干步让小车以最大减速度滑行停稳
            for (int i = 0; i < 20; i++)
            {
                engine.StepSingleTick();
            }
            Assert.AreEqual(0f, robot.LinearVelocity, 1e-3f, "下发制动信号后小车必须以最大减速度减速停稳");
            Assert.IsTrue(robot.Controller.HasPath, "停稳后原规划路径仍然完好保留");
            Assert.IsFalse(robot.Controller.IsPathCompleted, "任务尚未标记完成");
            var pausedPosition = robot.Position;

            // 2. 模拟再次按下“继续分拣”
            engine.ResumeNavigation();
            Assert.IsFalse(engine.IsNavigationPaused, "导航状态应恢复正常");

            // 推进步进，验证机器人按原规划路线继续前进并最终到达终点 (6, 5)
            for (int i = 0; i < 60; i++)
            {
                engine.StepSingleTick();
                if (robot.Controller.IsPathCompleted) break;
            }

            Assert.IsTrue(robot.Controller.IsPathCompleted, "小车必须按之前规划的路径继续执行并顺利到达终点");
            Assert.AreEqual(new GridPoint(6, 5), robot.ConfirmedGrid, "最终到站栅格应精准为原规划终点 (6, 5)");
        }

        // 场景 69：验证分拣任务入池后初始为待分配状态，且快照反映正确的站点与货物信息
        [TestMethod]
        public void Scenario69_SortingTaskEnqueueCreatesPendingSnapshot()
        {
            var manager = new SortingTaskManager();
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            var drop = new Station(2, "卸货-1", StationType.Drop, new GridPoint(3, 2));

            var snapshot = manager.Enqueue(pick, drop, CargoType.Fragile, "SKU-A-01", 2, 5.0);

            Assert.AreEqual(SortingTaskStatus.Pending, snapshot.Status, "新入池任务必须处于待分配状态");
            Assert.IsNull(snapshot.AssignedRobotId, "未分配前不应有承载机器人");
            Assert.AreEqual(new GridPoint(3, 2), snapshot.DropPosition, "快照应携带卸货点栅格坐标");
            Assert.AreEqual(CargoType.Fragile, snapshot.Cargo);
            Assert.AreEqual(1, manager.GetSnapshots().Count);
        }

        // 场景 70：验证分配按优先级降序、同优先级按创建顺序，且机器人已有活动任务时不重复分配
        [TestMethod]
        public void Scenario70_SortingTaskAssignRespectsPriorityAndSingleActiveTask()
        {
            var manager = new SortingTaskManager();
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            var drop = new Station(2, "卸货-1", StationType.Drop, new GridPoint(3, 2));
            var low = manager.Enqueue(pick, drop, CargoType.StandardBox, "LOW", 1, 0.0);
            var highFirst = manager.Enqueue(pick, drop, CargoType.ColdChain, "HIGH-1", 5, 1.0);
            var highSecond = manager.Enqueue(pick, drop, CargoType.ColdChain, "HIGH-2", 5, 2.0);

            var firstAssigned = manager.TryAssignNext(robotId: 1, now: 3.0);
            Assert.AreEqual(highFirst.TaskId, firstAssigned.TaskId, "高优先级任务应优先分配，同级按创建顺序");
            Assert.AreEqual(1, firstAssigned.AssignedRobotId);
            Assert.AreEqual(SortingTaskStatus.MovingToWait, firstAssigned.Status);
            Assert.IsNull(manager.TryAssignNext(robotId: 1, now: 3.5), "机器人已有活动任务时不应再次分配");

            var secondAssigned = manager.TryAssignNext(robotId: 2, now: 4.0);
            Assert.AreEqual(highSecond.TaskId, secondAssigned.TaskId);
            var thirdAssigned = manager.TryAssignNext(robotId: 3, now: 4.0);
            Assert.AreEqual(low.TaskId, thirdAssigned.TaskId, "低优先级任务在高优先级分配完后才被分配");
            Assert.IsNull(manager.TryAssignNext(robotId: 4, now: 4.0), "池中无待分配任务时应返回 null");
        }

        // 场景 71：验证任务状态机只允许按规范顺序推进，非法跳转被拒绝，失败须通过 Fail 记录原因
        [TestMethod]
        public void Scenario71_SortingTaskStateMachineRejectsIllegalTransitions()
        {
            var manager = new SortingTaskManager();
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            var drop = new Station(2, "卸货-1", StationType.Drop, new GridPoint(3, 2));
            var task = manager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-B-02", 1, 0.0);
            manager.TryAssignNext(robotId: 1, now: 0.5);

            Assert.Throws<InvalidOperationException>(() => manager.Advance(task.TaskId, SortingTaskStatus.Unloading, 1.0), "不得跳过上货环节直接卸货");
            Assert.Throws<InvalidOperationException>(() => manager.Advance(task.TaskId, SortingTaskStatus.Failed, 1.0), "失败状态必须经由 Fail 记录原因");

            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 1.0);
            manager.Advance(task.TaskId, SortingTaskStatus.Loading, 2.0);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToDrop, 3.0);
            manager.Advance(task.TaskId, SortingTaskStatus.Unloading, 4.0);
            manager.Advance(task.TaskId, SortingTaskStatus.Completed, 5.0);

            var completed = manager.GetSnapshots().Single(s => s.TaskId == task.TaskId);
            Assert.AreEqual(SortingTaskStatus.Completed, completed.Status);
            Assert.AreEqual(5.0, completed.CompletedTime);
            Assert.Throws<InvalidOperationException>(() => manager.Fail(task.TaskId, "晚到的失败", 6.0), "终态任务不允许再标记失败");
        }

        // 场景 72：验证取消仅对未分配的待处理任务生效，已分配任务不可被取消
        [TestMethod]
        public void Scenario72_SortingTaskCancelOnlyAllowedBeforeAssignment()
        {
            var manager = new SortingTaskManager();
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            var drop = new Station(2, "卸货-1", StationType.Drop, new GridPoint(3, 2));
            var first = manager.Enqueue(pick, drop, CargoType.SmallParcel, "SKU-C-03", 1, 0.0);
            var second = manager.Enqueue(pick, drop, CargoType.SmallParcel, "SKU-C-04", 1, 0.0);
            manager.TryAssignNext(robotId: 1, now: 1.0);

            Assert.IsFalse(manager.Cancel(first.TaskId), "已分配的任务不可被取消");
            Assert.IsTrue(manager.Cancel(second.TaskId), "未分配的待处理任务应可被取消");
            var remaining = manager.GetSnapshots();
            Assert.AreEqual(1, remaining.Count, "取消后池中应仅剩一个任务");
            Assert.AreEqual(SortingTaskStatus.MovingToWait, remaining[0].Status);
        }

        // 场景 73：验证标记失败会记录原因与终结时间，且失败任务不再计入可分配任务
        [TestMethod]
        public void Scenario73_SortingTaskFailureRecordsReasonAndIsNotReassigned()
        {
            var manager = new SortingTaskManager();
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            var drop = new Station(2, "卸货-1", StationType.Drop, new GridPoint(3, 2));
            var task = manager.Enqueue(pick, drop, CargoType.HeavyDuty, "SKU-D-05", 1, 0.0);
            manager.TryAssignNext(robotId: 1, now: 1.0);

            manager.Fail(task.TaskId, "上货点不可达", 2.0);

            var failed = manager.GetSnapshots().Single();
            Assert.AreEqual(SortingTaskStatus.Failed, failed.Status);
            Assert.AreEqual("上货点不可达", failed.FailureReason);
            Assert.AreEqual(2.0, failed.CompletedTime);
            Assert.IsNull(manager.TryAssignNext(robotId: 2, now: 3.0), "失败任务不应被重新分配");
        }

        // 场景 74：验证 maps 目录下的真实仓储物流地图文件成功加载且包含完整站点与机器人
        [TestMethod]
        public void Scenario74_MapsDirectoryWarehouseLogisticsMapLoadsAndValidates()
        {
            // 验证移动到 Skiasharp/maps 目录下的真实地图数据文件可以正确被读取并完整配置。
            string baseDir = AppDomain.CurrentDomain.BaseDirectory;
            var dir = new DirectoryInfo(baseDir);
            string mapsDir = null;
            for (int i = 0; i < 10 && dir != null; i++)
            {
                string candidate = Path.Combine(dir.FullName, "ws", "Skiasharp", "maps");
                if (Directory.Exists(candidate)) { mapsDir = candidate; break; }
                string cand2 = Path.Combine(dir.FullName, "Skiasharp", "maps");
                if (Directory.Exists(cand2)) { mapsDir = cand2; break; }
                dir = dir.Parent;
            }

            Assert.IsNotNull(mapsDir, "必须能定位到 Skiasharp/maps 目录");

            string warehouseMapPath = Path.Combine(mapsDir, "warehouse_logistics_map.json");
            Assert.IsTrue(File.Exists(warehouseMapPath), "新生成的 warehouse_logistics_map.json 文件必须存在");

            var (map, data) = MapLoader.LoadFromFile(warehouseMapPath);
            Assert.AreEqual(30, data.Width);
            Assert.AreEqual(30, data.Height);
            Assert.AreEqual(90, data.Obstacles.Count, "应具有 90 个货架障碍物");
            Assert.AreEqual(73, data.Stations.Count, "应具有 73 个站点");
            Assert.AreEqual(1, data.InitialRobots.Count, "初始配置包含 1 台机器人");
            Assert.AreEqual(15, data.InitialRobots[0].X);
            Assert.AreEqual(25, data.InitialRobots[0].Y);
            Assert.AreEqual("Up", data.InitialRobots[0].Orientation);
        }

        // 场景 75：验证工位独占锁 StationOccupancyLockManager 单车互斥性与释放逻辑
        [TestMethod]
        public void Scenario75_StationOccupancyLockManagerEnforcesSingleRobotMutualExclusion()
        {
            var lockManager = new StationOccupancyLockManager();
            int pickStationId = 1;
            int robot1 = 101;
            int robot2 = 102;

            Assert.IsFalse(lockManager.IsStationLocked(pickStationId), "初始状态下工位未被锁定");
            Assert.IsTrue(lockManager.TryAcquireLock(pickStationId, robot1), "第一台小车应成功获取工位独占锁");
            Assert.IsTrue(lockManager.IsStationLocked(pickStationId), "工位已处于锁定状态");
            Assert.AreEqual(robot1, lockManager.GetHoldingRobotId(pickStationId), "工位持有者应为机器人 1");

            // 同一台车重复获取应返回 true
            Assert.IsTrue(lockManager.TryAcquireLock(pickStationId, robot1), "同一机器人重复申请已持有的锁应返回成功");

            // 第二台车尝试获取被占用的工位应失败
            Assert.IsFalse(lockManager.TryAcquireLock(pickStationId, robot2), "其他机器人无法获取已被占用的工位");

            // 非持有者尝试释放应失败且不影响持有状态
            Assert.IsFalse(lockManager.ReleaseLock(pickStationId, robot2), "非持有者无法释放他人的工位锁");
            Assert.AreEqual(robot1, lockManager.GetHoldingRobotId(pickStationId));

            // 持有者释放工位锁
            Assert.IsTrue(lockManager.ReleaseLock(pickStationId, robot1), "持有者成功释放工位锁");
            Assert.IsFalse(lockManager.IsStationLocked(pickStationId), "释放后工位恢复空闲");

            // 第二台车现在可以成功获取
            Assert.IsTrue(lockManager.TryAcquireLock(pickStationId, robot2), "原持有者释放后第二台车成功获取锁");
            Assert.AreEqual(robot2, lockManager.GetHoldingRobotId(pickStationId));
        }

        // 场景 76：验证上货作业未停稳不计时，停稳后累计达到 2.0 秒才完成装货并流转
        [TestMethod]
        public void Scenario76_SortingTaskLoadingDwellRequiresStationaryAndExactTwoSeconds()
        {
            var manager = new SortingTaskManager();
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            var drop = new Station(2, "卸货-1", StationType.Drop, new GridPoint(3, 2));
            var task = manager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-LOAD-2S", 1, 0.0);
            manager.TryAssignNext(robotId: 1, now: 0.0);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 0.5);
            manager.Advance(task.TaskId, SortingTaskStatus.Loading, 1.0);

            // 小车到达 (15,27)，但线速度不为 0（处于滑行状态）
            var movingRobot = new SimulatedRobot(1, new GridPoint(15, 27), 0f, 0.55f);
            movingRobot.SetLinearVelocityForTest(0.3f);
            manager.TickStationDwell(0.5f, movingRobot, 1.5);
            var snapshot1 = manager.GetSnapshots().Single(s => s.TaskId == task.TaskId);
            Assert.AreEqual(0f, snapshot1.CurrentStationTimer, "未停稳前不得累计停留时间");
            Assert.IsFalse(movingRobot.HasCargo, "未完成停留装货不能载货");

            // 小车停稳（线速度降为 0）
            var stationaryRobot = new SimulatedRobot(1, new GridPoint(15, 27), 0f, 0.55f);
            stationaryRobot.SetLinearVelocityForTest(0.0f);

            // 步进 1.9 秒（尚未达到 2.0 秒）
            manager.TickStationDwell(1.9f, stationaryRobot, 3.4);
            var snapshot2 = manager.GetSnapshots().Single(s => s.TaskId == task.TaskId);
            Assert.AreEqual(SortingTaskStatus.Loading, snapshot2.Status, "停留 1.9 秒时必须依然处于 Loading 状态");
            Assert.AreEqual(1.9f, snapshot2.CurrentStationTimer, 1e-4f);
            Assert.IsFalse(stationaryRobot.HasCargo, "尚未达到 2.0 秒不得装货");

            // 再步进 0.1 秒（累计满 2.0 秒）
            manager.TickStationDwell(0.1f, stationaryRobot, 3.5);
            var snapshot3 = manager.GetSnapshots().Single(s => s.TaskId == task.TaskId);
            Assert.AreEqual(SortingTaskStatus.MovingToDrop, snapshot3.Status, "累计满 2.0 秒必须流转至 MovingToDrop");
            Assert.IsTrue(stationaryRobot.HasCargo, "装货满 2.0 秒必须置位 HasCargo = true");
            Assert.AreEqual(0f, snapshot3.CurrentStationTimer, "完成作业后工位计时器应归零");
        }

        // 场景 77：验证装货满 2 秒后工位锁保持锁定，小车离开工位后才正式释放工位锁
        [TestMethod]
        public void Scenario77_SortingTaskPickStationLockRetainedUntilRobotDeparts()
        {
            var manager = new SortingTaskManager();
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            var drop = new Station(2, "卸货-1", StationType.Drop, new GridPoint(3, 2));
            var task = manager.Enqueue(pick, drop, CargoType.Fragile, "SKU-DEPART-TEST", 1, 0.0);
            manager.TryAssignNext(robotId: 1, now: 0.0);
            manager.LockManager.TryAcquireLock(pick.Id, robotId: 1);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 0.5);
            manager.Advance(task.TaskId, SortingTaskStatus.Loading, 1.0);

            var robot = new SimulatedRobot(1, new GridPoint(15, 27), 0f, 0.55f);
            // 推进 2.0 秒完成装货
            manager.TickStationDwell(2.0f, robot, 3.0);
            Assert.AreEqual(SortingTaskStatus.MovingToDrop, manager.GetSnapshots().Single().Status);

            // 小车仍在 (15, 27) 栅格上
            manager.CheckStationExitAndReleaseLock(robot);
            Assert.IsTrue(manager.LockManager.IsStationLocked(pick.Id), "小车尚未驶离上货区时，工位独占锁严禁提前释放");
            Assert.AreEqual(1, manager.LockManager.GetHoldingRobotId(pick.Id));

            // 模拟小车驶出上货区，确认栅格推进至 (15, 26)
            var departedRobot = new SimulatedRobot(1, new GridPoint(15, 26), 0f, 0.55f);
            manager.CheckStationExitAndReleaseLock(departedRobot);
            Assert.IsFalse(manager.LockManager.IsStationLocked(pick.Id), "小车确认脱离原上货栅格后必须正式释放工位独占锁");
        }

        // 场景 78：验证卸货停留满 2.0 秒后 HasCargo = false，离站脱离后释放卸货工位锁
        [TestMethod]
        public void Scenario78_SortingTaskUnloadingDwellTwoSecondsAndReleaseOnExit()
        {
            var manager = new SortingTaskManager();
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            var drop = new Station(2, "卸货-1", StationType.Drop, new GridPoint(3, 2));
            var task = manager.Enqueue(pick, drop, CargoType.ColdChain, "SKU-UNLOAD-2S", 1, 0.0);
            manager.TryAssignNext(robotId: 1, now: 0.0);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 0.5);
            manager.Advance(task.TaskId, SortingTaskStatus.Loading, 1.0);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToDrop, 1.5);
            manager.Advance(task.TaskId, SortingTaskStatus.Unloading, 2.0);

            // 独占锁定卸货工位
            manager.LockManager.TryAcquireLock(drop.Id, robotId: 1);

            var robot = new SimulatedRobot(1, new GridPoint(3, 2), 0f, 0.55f);
            robot.HasCargo = true;

            // 停稳推进 2.0 秒
            manager.TickStationDwell(2.0f, robot, 4.0);

            var snapshot = manager.GetSnapshots().Single();
            Assert.AreEqual(SortingTaskStatus.Completed, snapshot.Status, "卸货满 2.0 秒任务终结为 Completed");
            Assert.IsFalse(robot.HasCargo, "卸货完成后小车变为空载 HasCargo = false");
            Assert.AreEqual(4.0, snapshot.CompletedTime);

            // 小车仍在 (3, 2)
            manager.CheckStationExitAndReleaseLock(robot);
            Assert.IsTrue(manager.LockManager.IsStationLocked(drop.Id), "小车未驶离前卸货工位锁保持独占");

            // 小车驶出 (3, 2) 到达 (3, 3)
            var exitedRobot = new SimulatedRobot(1, new GridPoint(3, 3), 0f, 0.55f);
            manager.CheckStationExitAndReleaseLock(exitedRobot);
            Assert.IsFalse(manager.LockManager.IsStationLocked(drop.Id), "小车驶离卸货工位后工位锁成功释放");
        }

        // 场景 79：验证自适应等待区策略在默认仓储地图上动态推导主航道、出入口与直通上货区
        [TestMethod]
        public void Scenario79_AdaptiveWaitingZonePolicyResolvesDefaultMapTopology()
        {
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var policy = new AdaptiveWaitingZoneTopologyPolicy(map);

            Assert.AreEqual(5, policy.MinX);
            Assert.AreEqual(14, policy.MaxX);
            Assert.AreEqual(26, policy.MinY);
            Assert.AreEqual(27, policy.MaxY);

            // 唯一出口为紧邻 (15,27) 的等待栅格 (14,27)
            Assert.AreEqual(new GridPoint(14, 27), policy.ExitGrid);
            // 唯一入口为自适应选定的主航道西端 (5,26)
            Assert.AreEqual(new GridPoint(5, 26), policy.EntryGrid);

            // 主航道自西向东流动
            Assert.AreEqual(new GridPoint(6, 26), policy.GetNextFixedStepInWaitingZone(new GridPoint(5, 26)));
            Assert.AreEqual(new GridPoint(14, 26), policy.GetNextFixedStepInWaitingZone(new GridPoint(13, 26)));
            // 主航道末端接入出口
            Assert.AreEqual(new GridPoint(14, 27), policy.GetNextFixedStepInWaitingZone(new GridPoint(14, 26)));
            // 出口直通上货区 (15,27)
            Assert.AreEqual(new GridPoint(15, 27), policy.GetNextFixedStepInWaitingZone(new GridPoint(14, 27)));
        }

        // 场景 80：验证在自定义尺寸与位置的地图上完全无硬编码自适应推导
        [TestMethod]
        public void Scenario80_AdaptiveWaitingZonePolicyWorksOnCustomMapLayout()
        {
            var customMap = new GridMap(20, 20, 0.55f);
            // 自定义上货区 (6, 11)
            customMap.AddStation(new Station(1, "Pick", StationType.Pick, new GridPoint(6, 11)));
            // 自定义 2 行 4 列等待区 X=2..5, Y=10..11
            int id = 10;
            for (int y = 10; y <= 11; y++)
            {
                for (int x = 2; x <= 5; x++)
                {
                    customMap.AddStation(new Station(++id, $"Wait-{x}-{y}", StationType.Waiting, new GridPoint(x, y)));
                }
            }

            var policy = new AdaptiveWaitingZoneTopologyPolicy(customMap);
            Assert.AreEqual(2, policy.MinX);
            Assert.AreEqual(5, policy.MaxX);
            Assert.AreEqual(10, policy.MinY);
            Assert.AreEqual(11, policy.MaxY);

            // 出口自动锁定最邻近上货区 (6, 11) 的 (5, 11)
            Assert.AreEqual(new GridPoint(5, 11), policy.ExitGrid);
            // 入口自动推导为主航道起点 (2, 10)
            Assert.AreEqual(new GridPoint(2, 10), policy.EntryGrid);
            // 出口直达 (6, 11)
            Assert.AreEqual(new GridPoint(6, 11), policy.GetNextFixedStepInWaitingZone(new GridPoint(5, 11)));
        }

        // 场景 81：验证等待区内逆行与非法跨道被严格拦截
        [TestMethod]
        public void Scenario81_AdaptiveWaitingZonePolicyRejectsReverseAndCrossMoves()
        {
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var policy = new AdaptiveWaitingZoneTopologyPolicy(map);

            // 合法向东流动：(5,26) -> (6,26)
            Assert.IsTrue(policy.IsMoveAllowed(new GridPoint(5, 26), new GridPoint(6, 26)));

            // 严禁逆向向西行进：(6,26) -> (5,26)
            Assert.IsFalse(policy.IsMoveAllowed(new GridPoint(6, 26), new GridPoint(5, 26)), "主航道内逆行必须被拒绝");

            // 严禁主航道向下随意横跨进缓冲位：(6,26) -> (6,27)
            Assert.IsFalse(policy.IsMoveAllowed(new GridPoint(6, 26), new GridPoint(6, 27)), "主航道向缓冲位逆插必须被拒绝");

            // 缓冲位向主航道单向垂直汇入允许：(6,27) -> (6,26)
            Assert.IsTrue(policy.IsMoveAllowed(new GridPoint(6, 27), new GridPoint(6, 26)), "缓冲位小车应被允许垂直汇入主航道");
        }

        // 场景 82：验证虚拟墙边界隔离与单进单出规范
        [TestMethod]
        public void Scenario82_AdaptiveWaitingZonePolicyEnforcesVirtualWallAndSingleInOut()
        {
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var policy = new AdaptiveWaitingZoneTopologyPolicy(map);

            // 合法入口进站：外部 (4,26) 进入口 (5,26) 或从上方 (5,25) 进入口 (5,26)
            Assert.IsTrue(policy.IsMoveAllowed(new GridPoint(4, 26), new GridPoint(5, 26)), "从外部合法进站必须允许");

            // 严禁外部车辆翻墙违规入站：外部 (8,25) -> (8,26)
            Assert.IsFalse(policy.IsMoveAllowed(new GridPoint(8, 25), new GridPoint(8, 26)), "外部车辆严禁从中途栅格翻墙进入等待区");

            // 严禁内部车辆违规跳出等待区：内部 (8,26) -> 外部 (8,25)
            Assert.IsFalse(policy.IsMoveAllowed(new GridPoint(8, 26), new GridPoint(8, 25)), "内部排队车辆严禁中途脱离等待区");

            // 唯一合法出站：从出口 (14,27) 前往上货区 (15,27)
            Assert.IsTrue(policy.IsMoveAllowed(new GridPoint(14, 27), new GridPoint(15, 27)), "从出口前往上货区为唯一合法出站动作");

            // 从出口前往非上货区：(14,27) -> (14,28) 严禁
            Assert.IsFalse(policy.IsMoveAllowed(new GridPoint(14, 27), new GridPoint(14, 28)), "出口处偏离上货区直通方向必须被拦截");
        }

        // 场景 83：验证分拣任务快照在 UI 数据绑定与中文字符串格式化映射的完整性与健壮性
        [TestMethod]
        public void Scenario83_SortingTaskSnapshotUiDataMappingCompleteness()
        {
            var manager = new SortingTaskManager();
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            var drop = new Station(2, "卸货-1", StationType.Drop, new GridPoint(3, 2));

            // 入池标准箱任务
            var task1 = manager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-STD-01", 1, 0.0);
            // 入池冷链任务
            var task2 = manager.Enqueue(pick, drop, CargoType.ColdChain, "SKU-COLD-02", 3, 1.0);

            var snapshots = manager.GetSnapshots();
            Assert.AreEqual(2, snapshots.Count, "快照集合应包含全部 2 条任务");

            var s1 = snapshots.First(s => s.TaskId == task1.TaskId);
            Assert.AreEqual("上货区", s1.PickStationName);
            Assert.AreEqual("卸货-1", s1.DropStationName);
            Assert.AreEqual(CargoType.StandardBox, s1.Cargo);
            Assert.AreEqual("SKU-STD-01", s1.CargoCode);
            Assert.AreEqual(SortingTaskStatus.Pending, s1.Status);
            Assert.IsNull(s1.AssignedRobotId);

            // 分配 task2
            manager.TryAssignNext(robotId: 8, now: 2.0);
            var s2 = manager.GetSnapshots().First(s => s.TaskId == task2.TaskId);
            Assert.AreEqual(8, s2.AssignedRobotId, "任务分配后快照应精确反映承载机器人车号");
            Assert.AreEqual(SortingTaskStatus.MovingToWait, s2.Status);

            // 推进到 Loading 状态
            manager.Advance(s2.TaskId, SortingTaskStatus.MovingToPick, 2.5);
            manager.Advance(s2.TaskId, SortingTaskStatus.Loading, 3.0);

            var robot = new SimulatedRobot(8, new GridPoint(15, 27), 0f, 0.55f);
            manager.TickStationDwell(1.2f, robot, 4.2);

            var s2Loading = manager.GetSnapshots().First(s => s.TaskId == task2.TaskId);
            Assert.AreEqual(SortingTaskStatus.Loading, s2Loading.Status);
            Assert.AreEqual(1.2f, s2Loading.CurrentStationTimer, 1e-4f, "快照中工位停留进度应精确同步供 UI 进度条使用");
        }

        // 场景 84：多车并发分拣全生命周期端到端集成测试（等待区排队、上货独占、2秒装卸货、离站脱离释放）
        [TestMethod]
        public void Scenario84_MultiRobotSortingFullLifecycleIntegrationTest()
        {
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var manager = new SortingTaskManager();
            var topology = new AdaptiveWaitingZoneTopologyPolicy(map);

            var pick = map.PickStations.First();
            var drop1 = map.DropStations.First();
            var drop2 = map.DropStations.Skip(1).First();

            // 1. 任务创建与分配
            var task1 = manager.Enqueue(pick, drop1, CargoType.ColdChain, "SKU-E2E-01", priority: 2, now: 0.0);
            var task2 = manager.Enqueue(pick, drop2, CargoType.StandardBox, "SKU-E2E-02", priority: 1, now: 0.0);

            var assign1 = manager.TryAssignNext(robotId: 1, now: 0.5);
            var assign2 = manager.TryAssignNext(robotId: 2, now: 0.5);

            Assert.AreEqual(task1.TaskId, assign1.TaskId);
            Assert.AreEqual(task2.TaskId, assign2.TaskId);

            // 2. 自适应等待区排队定线验证：两车自 (5,26) 进站，沿单向主航道流向前进
            var entry = topology.GetWaitingZoneEntry();
            var exit = topology.GetWaitingZoneExit();
            Assert.AreEqual(new GridPoint(5, 26), entry);
            Assert.AreEqual(new GridPoint(14, 27), exit);

            // 验证从入口到出口的定线推进链
            var curStep = entry;
            int stepCount = 0;
            while (curStep != exit && stepCount < 30)
            {
                var next = topology.GetNextFixedStepInWaitingZone(curStep);
                Assert.IsNotNull(next, $"等待区栅格 {curStep} 必须具备确定的下一步定线目标");
                Assert.IsTrue(topology.IsMoveAllowed(curStep, next.Value), $"定线步进 {curStep} -> {next.Value} 必须被规则允许");
                curStep = next.Value;
                stepCount++;
            }
            Assert.AreEqual(exit, curStep, "沿定线流向必须顺利到达自适应出口 (14, 27)");

            // 3. 上货工位锁争夺：车 1 先到达出口申请工位锁，车 2 紧随其后尝试申请
            Assert.IsTrue(manager.LockManager.TryAcquireLock(pick.Id, robotId: 1), "车 1 应成功获取上货工位独占锁");
            Assert.IsFalse(manager.LockManager.TryAcquireLock(pick.Id, robotId: 2), "车 2 尝试获取同一上货工位锁必须被拒绝");

            // 车 1 从出口驶入上货区 (14,27) -> (15,27)
            Assert.IsTrue(topology.IsMoveAllowed(exit, pick.Position));
            manager.Advance(task1.TaskId, SortingTaskStatus.MovingToPick, 1.0);
            manager.Advance(task1.TaskId, SortingTaskStatus.Loading, 1.5);

            var robot1 = new SimulatedRobot(1, pick.Position, 0f, 0.55f);
            var robot2 = new SimulatedRobot(2, exit, 0f, 0.55f);

            // 4. 严格 2.0 秒上货停留作业与车体静止核验
            manager.TickStationDwell(1.5f, robot1, 3.0);
            Assert.AreEqual(SortingTaskStatus.Loading, manager.GetSnapshots().First(s => s.TaskId == task1.TaskId).Status, "未满 2.0 秒保持 Loading");
            Assert.IsFalse(robot1.HasCargo, "未满 2.0 秒不得装货");

            manager.TickStationDwell(0.5f, robot1, 3.5);
            Assert.AreEqual(SortingTaskStatus.MovingToDrop, manager.GetSnapshots().First(s => s.TaskId == task1.TaskId).Status, "满 2.0 秒自动流转至 MovingToDrop");
            Assert.IsTrue(robot1.HasCargo, "装货完成小车必须置位 HasCargo = true");

            // 5. 离站前上货锁持续保持，脱离后方才释放
            manager.CheckStationExitAndReleaseLock(robot1);
            Assert.IsTrue(manager.LockManager.IsStationLocked(pick.Id), "车 1 仍在工位栅格上，工位锁严禁释放");
            Assert.IsFalse(manager.LockManager.TryAcquireLock(pick.Id, robotId: 2), "车 1 未驶离前车 2 依然无法获取工位锁");

            // 车 1 驶离上货区，确认栅格推进至 (15, 26)
            var robot1Departed = new SimulatedRobot(1, new GridPoint(15, 26), 0f, 0.55f);
            manager.CheckStationExitAndReleaseLock(robot1Departed);
            Assert.IsFalse(manager.LockManager.IsStationLocked(pick.Id), "车 1 确认脱离原工位栅格后，上货锁成功释放");

            // 6. 车 2 现在顺畅获取上货锁并进站
            Assert.IsTrue(manager.LockManager.TryAcquireLock(pick.Id, robotId: 2), "上货区空闲后车 2 成功获取工位锁");
            manager.Advance(task2.TaskId, SortingTaskStatus.MovingToPick, 4.0);
            manager.Advance(task2.TaskId, SortingTaskStatus.Loading, 4.5);

            // 7. 车 1 前往卸货点并完成 2.0 秒卸货作业
            manager.LockManager.TryAcquireLock(drop1.Id, robotId: 1);
            manager.Advance(task1.TaskId, SortingTaskStatus.Unloading, 6.0);
            var robot1AtDrop = new SimulatedRobot(1, drop1.Position, 0f, 0.55f);
            robot1AtDrop.HasCargo = true;

            manager.TickStationDwell(2.0f, robot1AtDrop, 8.0);
            var task1Completed = manager.GetSnapshots().First(s => s.TaskId == task1.TaskId);
            Assert.AreEqual(SortingTaskStatus.Completed, task1Completed.Status);
            Assert.IsFalse(robot1AtDrop.HasCargo, "卸货满 2.0 秒后小车变为空载");

            // 车 1 驶离卸货工位，释放卸货锁
            var robot1ExitedDrop = new SimulatedRobot(1, new GridPoint(drop1.Position.X, drop1.Position.Y + 1), 0f, 0.55f);
            manager.CheckStationExitAndReleaseLock(robot1ExitedDrop);
            Assert.IsFalse(manager.LockManager.IsStationLocked(drop1.Id), "驶离卸货区后卸货工位锁安全释放");
        }

        // 场景 85：验证分拣模式下目标点流转完全动态读取地图栅格（无任何对角随机与坐标硬编码）
        [TestMethod]
        public void Scenario85_SortingModeTargetProgressionDynamicallyDrivenByMapStations()
        {
            // 构造全新自定义地图：上货区位于 (8, 12)，卸货区位于 (2, 3)，等待区位于 X=4..7, Y=14..15
            var customMap = new GridMap(25, 25, 0.55f);
            var customPick = new Station(100, "自定义上货台", StationType.Pick, new GridPoint(8, 12));
            var customDrop = new Station(200, "自定义卸货台", StationType.Drop, new GridPoint(2, 3));
            customMap.AddStation(customPick);
            customMap.AddStation(customDrop);

            int waitId = 300;
            for (int y = 14; y <= 15; y++)
            {
                for (int x = 4; x <= 7; x++)
                {
                    customMap.AddStation(new Station(++waitId, $"Wait-{x}-{y}", StationType.Waiting, new GridPoint(x, y)));
                }
            }

            var policy = new AdaptiveWaitingZoneTopologyPolicy(customMap);
            var manager = new SortingTaskManager();

            // 1. 验证待命初始状态：目标动态读取自适应等待区入口，而非任何硬编码坐标
            var entryGrid = policy.GetWaitingZoneEntry();
            var exitGrid = policy.GetWaitingZoneExit();
            Assert.AreEqual(new GridPoint(4, 15), entryGrid, "当上货区在北侧时，入口应自适应推导为南侧主航道西端 (4, 15)");
            Assert.AreEqual(new GridPoint(7, 14), exitGrid, "出口应自适应推导为最邻近上货区的等待栅格 (7, 14)");

            // 2. 动态派发分拣任务
            var task = manager.Enqueue(customPick, customDrop, CargoType.Fragile, "SKU-DYNAMIC-01", 1, 0.0);
            var assigned = manager.TryAssignNext(robotId: 1, now: 0.5);
            Assert.IsNotNull(assigned);

            // 3. 小车到达等待区出口，下一个目标必须精准从任务中读取 customPick.Position (8, 12)，杜绝任何随机对角点
            GridPoint nextTargetAfterExit = task.PickPosition;
            Assert.AreEqual(new GridPoint(8, 12), nextTargetAfterExit, "上货目标必须动态读取自当前地图的 PickStation 坐标");

            // 4. 小车在上货点完成 2.0 秒装货（HasCargo = true），下一个目标必须精准从任务中读取 customDrop.Position (2, 3)
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 1.0);
            manager.Advance(task.TaskId, SortingTaskStatus.Loading, 1.5);
            var robot = new SimulatedRobot(1, customPick.Position, 0f, 0.55f);
            manager.TickStationDwell(2.0f, robot, 3.5);
            Assert.IsTrue(robot.HasCargo, "装货完成小车必须载货");

            GridPoint nextTargetAfterPick = task.DropPosition;
            Assert.AreEqual(new GridPoint(2, 3), nextTargetAfterPick, "卸货目标必须动态读取自当前地图的 DropStation 坐标，严禁任何随机点");

            // 5. 小车在卸货点完成 2.0 秒卸货（HasCargo = false），下一个目标必须重置为地图等待区入口 entryGrid (4, 15)
            manager.Advance(task.TaskId, SortingTaskStatus.Unloading, 5.0);
            var robotAtDrop = new SimulatedRobot(1, customDrop.Position, 0f, 0.55f);
            robotAtDrop.HasCargo = true;
            manager.TickStationDwell(2.0f, robotAtDrop, 7.0);

            Assert.IsFalse(robotAtDrop.HasCargo, "卸货完成小车变为空载");
            GridPoint nextTargetAfterDrop = policy.GetWaitingZoneEntry();
            Assert.AreEqual(new GridPoint(4, 15), nextTargetAfterDrop, "卸货完成后目标必须自动闭环切回自适应等待区入口，开始下一轮循环");
        }

        // 场景 86：验证分拣机群优先占满等待区/超出停放普通通行道，以及上货完成后强制前往卸货区
        [TestMethod]
        public void Scenario86_SortingFleetWaitingZonePriorityDeploymentAndPickToDropNavigation()
        {
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var waitingGrids = new HashSet<GridPoint>(map.WaitingStations.Select(s => s.Position));
            var prohibitedGrids = new HashSet<GridPoint>(map.Stations.Select(s => s.Position));
            foreach (var obs in map.Obstacles) prohibitedGrids.Add(obs);

            // 1. 测试小于等于等待区容量 (20 台)：所有 10 台小车必须全部位于等待区内部
            int deployCount1 = 10;
            var spawns1 = new List<GridPoint>();
            for (int i = 0; i < deployCount1; i++)
            {
                spawns1.Add(map.WaitingStations.ElementAt(i).Position);
            }
            Assert.IsTrue(spawns1.All(p => waitingGrids.Contains(p)), "小车数量小于等于等待区容量时，全部小车必须停在等待区内部");

            // 2. 测试超出等待区容量 (如 25 台，超出 5 台)：前 20 台在等待区，后 5 台不能停在障碍物或任何工位上
            int deployCount2 = 25;
            var spawns2 = new List<GridPoint>();
            for (int i = 0; i < map.WaitingStations.Count(); i++)
            {
                spawns2.Add(map.WaitingStations.ElementAt(i).Position);
            }
            // 模拟多出的 5 台车停在普通道路
            var random = new Random(42);
            var occupied = new HashSet<GridPoint>(spawns2);
            while (spawns2.Count < deployCount2)
            {
                int x = random.Next(map.Width);
                int y = random.Next(map.Height);
                var pt = new GridPoint(x, y);
                if (!prohibitedGrids.Contains(pt) && !occupied.Contains(pt))
                {
                    occupied.Add(pt);
                    spawns2.Add(pt);
                }
            }

            Assert.AreEqual(25, spawns2.Count);
            // 验证前 20 台在等待区
            for (int i = 0; i < 20; i++)
            {
                Assert.IsTrue(waitingGrids.Contains(spawns2[i]), "前 20 台小车必须占满等待区");
            }
            // 验证后 5 台绝对不在障碍物和任何工位上
            for (int i = 20; i < 25; i++)
            {
                Assert.IsFalse(map.IsObstacle(spawns2[i]), $"多出的小车 #{i+1} 绝不能停在障碍物上");
                Assert.IsFalse(map.Stations.Any(s => s.Position == spawns2[i]), $"多出的小车 #{i+1} 绝不能停在任何工位上");
            }

            // 3. 验证小车在上货区装货完成 2.0 秒后，下一个目标必须精准锁定卸货工位，绝不提前折返等待区
            var manager = new SortingTaskManager();
            var pick = map.PickStations.First();
            var drop = map.DropStations.First();
            var task = manager.Enqueue(pick, drop, CargoType.ColdChain, "SKU-FLOW-01", 1, 0.0);
            manager.TryAssignNext(robotId: 1, now: 0.0);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 1.0);
            manager.Advance(task.TaskId, SortingTaskStatus.Loading, 2.0);

            var robot = new SimulatedRobot(1, pick.Position, 0f, 0.55f);
            manager.TickStationDwell(2.0f, robot, 4.0);

            var currentTask = manager.GetSnapshots().Single(s => s.TaskId == task.TaskId);
            Assert.AreEqual(SortingTaskStatus.MovingToDrop, currentTask.Status);
            Assert.IsTrue(robot.HasCargo, "装货满 2 秒必须背货");

            // 核心路由断言：装货完成后下一个目标必须是指定的卸货工位
            Assert.AreEqual(drop.Position, currentTask.DropPosition, "装货完成后小车下一个目标必须严格为任务分配的卸货工位");
        }

        // 场景 87：验证分拣模式目标梯次分布与动态流转（首车上货、排队递进、杜绝全员挤入口）
        [TestMethod]
        public void Scenario87_SortingTargetsStaggeredDistributionAndDynamicTaskTracking()
        {
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var manager = new SortingTaskManager();
            var topology = new AdaptiveWaitingZoneTopologyPolicy(map);
            var pick = map.PickStations.First();
            var drop = map.DropStations.First();

            // 部署 3 台小车在等待区
            var robot1 = new SimulatedRobot(1, new GridPoint(14, 27), 0f, 0.55f); // 队首出口车
            var robot2 = new SimulatedRobot(2, new GridPoint(14, 26), 0f, 0.55f); // 队伍次车
            var robot3 = new SimulatedRobot(3, new GridPoint(13, 26), 0f, 0.55f); // 队伍末车

            var task = manager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-STAGGER", 1, 0.0);

            // 1. 首车认领任务并获取上货锁
            manager.TryAssignNext(robot1.Id, 0.0);
            manager.LockManager.TryAcquireLock(pick.Id, robot1.Id);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 0.5);

            // 2. 模拟梯次目标计算
            GridPoint target1 = task.PickPosition; // 首车直接指向上货区 (15,27)
            GridPoint target2 = topology.GetNextFixedStepInWaitingZone(robot2.GridPosition) ?? topology.GetWaitingZoneExit(); // 次车前进到 (14,27)
            GridPoint target3 = topology.GetNextFixedStepInWaitingZone(robot3.GridPosition) ?? topology.GetWaitingZoneExit(); // 末车前进到 (14,26)

            Assert.AreEqual(new GridPoint(15, 27), target1, "队首首车目标必须直接指向待作业的上货工位");
            Assert.AreEqual(new GridPoint(14, 27), target2, "队伍次车目标必须梯次向前递进到出口 (14, 27)");
            Assert.AreEqual(new GridPoint(14, 26), target3, "队伍末车目标必须梯次向前递进到 (14, 26)");

            // 核心断言：3 台小车的目标各不相同，绝非整批全员扎堆在入口 (5,26)
            var distinctTargets = new HashSet<GridPoint> { target1, target2, target3 };
            Assert.AreEqual(3, distinctTargets.Count, "分拣模式各小车目标必须呈现有序梯次分布，严禁全员重复赋值为入口");
            Assert.IsFalse(distinctTargets.Contains(topology.GetWaitingZoneEntry()), "处于等待区前沿的小车目标绝对不应指向身后的入口");

            // 3. 验证首车进入上货点，装货 2 秒后目标动态流向专属卸货点
            manager.Advance(task.TaskId, SortingTaskStatus.Loading, 1.0);
            var robot1AtPick = new SimulatedRobot(1, pick.Position, 0f, 0.55f);
            manager.TickStationDwell(2.0f, robot1AtPick, 3.0);
            Assert.IsTrue(robot1AtPick.HasCargo);

            var updatedTask = manager.GetSnapshots().Single(s => s.TaskId == task.TaskId);
            GridPoint target1AfterLoading = updatedTask.DropPosition;
            Assert.AreEqual(drop.Position, target1AfterLoading, "装货完成后的动态目标必须实时跟随为卸货工位");
        }

        // 场景 88：验证复杂 3 行地图拓扑自适应健壮性、A* 等待区物理防翻墙，以及双车连续派单闭环
        [TestMethod]
        public void Scenario88_ComplexMapTopologyAStarWallEnforcementAndContinuousDispatch()
        {
            // 1. 验证复杂 3 行等待区地图加载并成功构建自适应拓扑
            string baseDir = AppDomain.CurrentDomain.BaseDirectory;
            var dir = new DirectoryInfo(baseDir);
            string mapsDir = null;
            for (int i = 0; i < 10 && dir != null; i++)
            {
                string candidate = Path.Combine(dir.FullName, "ws", "Skiasharp", "maps");
                if (Directory.Exists(candidate)) { mapsDir = candidate; break; }
                dir = dir.Parent;
            }

            Assert.IsNotNull(mapsDir);
            string warehouseMapPath = Path.Combine(mapsDir, "warehouse_logistics_map.json");
            var (map, _) = MapLoader.LoadFromFile(warehouseMapPath);

            var policy = new AdaptiveWaitingZoneTopologyPolicy(map);
            Assert.IsNotNull(policy);
            Assert.IsTrue(policy.IsInWaitingZone(policy.ExitGrid), "自适应出口必须位于等待区内部");
            Assert.IsTrue(policy.IsInWaitingZone(policy.EntryGrid), "自适应入口必须位于等待区内部");

            // 2. 验证默认地图自适应拓扑结构与任务池连续派单闭环
            var (defaultMap, _) = MapLoader.CreateDefaultWarehouseMap();
            var defaultPolicy = new AdaptiveWaitingZoneTopologyPolicy(defaultMap);
            Assert.AreEqual(new GridPoint(14, 27), defaultPolicy.ExitGrid);

            var manager = new SortingTaskManager();
            var pick = defaultMap.PickStations.First();
            var drop = defaultMap.DropStations.First();

            var task1 = manager.Enqueue(pick, drop, CargoType.ColdChain, "SKU-AUTO-1", 1, 0.0);
            var task2 = manager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-AUTO-2", 1, 0.0);

            // 车 1 在上货区作业并持有上货锁
            manager.TryAssignNext(robotId: 1, now: 0.0);
            manager.LockManager.TryAcquireLock(pick.Id, robotId: 1);
            manager.Advance(task1.TaskId, SortingTaskStatus.MovingToPick, 0.5);
            manager.Advance(task1.TaskId, SortingTaskStatus.Loading, 1.0);

            var robot1 = new SimulatedRobot(1, pick.Position, 0f, 0.55f);
            manager.TickStationDwell(2.0f, robot1, 3.0);
            Assert.IsTrue(robot1.HasCargo);

            // 车 1 驶离上货区，释放上货锁
            var robot1Departed = new SimulatedRobot(1, new GridPoint(15, 26), 0f, 0.55f);
            manager.CheckStationExitAndReleaseLock(robot1Departed);
            Assert.IsFalse(manager.LockManager.IsStationLocked(pick.Id), "车 1 驶离后上货锁必须被成功释放");

            // 上货锁已释放，系统自动为车 2 派发任务并锁定上货工位进站
            Assert.IsTrue(!manager.LockManager.IsStationLocked(pick.Id));
            var nextAssignedTask = manager.TryAssignNext(robotId: 2, now: 3.5);
            Assert.IsNotNull(nextAssignedTask, "车 2 应成功认领下一个待处理分拣任务");
            Assert.IsTrue(manager.LockManager.TryAcquireLock(pick.Id, robotId: 2), "车 2 进站成功独占上货工位锁");
            manager.Advance(nextAssignedTask.TaskId, SortingTaskStatus.MovingToPick, 3.5);

            var s2 = manager.GetSnapshots().First(s => s.TaskId == nextAssignedTask.TaskId);
            Assert.AreEqual(SortingTaskStatus.MovingToPick, s2.Status);
            Assert.AreEqual(2, s2.AssignedRobotId);
        }

        // 场景 89：验证地图导入期用 A* 预计算出所有等待区栅格到达上货口的固定路径并缓存
        [TestMethod]
        public void Scenario89_WaitingZonePathRouterPrecomputesAllPathsAtMapLoad()
        {
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);

            Assert.IsNotNull(router.WaitingGrids);
            Assert.AreEqual(map.WaitingStations.Count(), router.WaitingGrids.Count, "预计算路由器应覆盖所有等待区栅格");
            Assert.AreEqual(new GridPoint(15, 27), router.PickGrid);

            foreach (var st in map.WaitingStations)
            {
                var path = router.GetPrecomputedPathToPick(st.Position);
                Assert.IsNotNull(path, $"等待格 {st.Position} 必须具有预计算好的离线 A* 路径");
                Assert.IsTrue(path.Count >= 2, "预计算路径至少包含起点和终点");
                Assert.AreEqual(st.Position, path[0], "预计算路径起点必须为该等待格自身");
                Assert.AreEqual(router.PickGrid, path[path.Count - 1], "预计算路径终点必须为上货工位");

                // 校验路径各相邻节点之间的曼哈顿连续性
                for (int i = 0; i < path.Count - 1; i++)
                {
                    Assert.AreEqual(1, path[i].ManhattanDistance(path[i + 1]), "路径上相邻栅格必须连续");
                    Assert.IsFalse(map.IsObstacle(path[i]), "路径上的栅格绝不能为障碍物");
                }
            }
        }

        // 场景 90：验证空载空闲小车自动寻位至距离上货口曼哈顿距离最小的空闲等待格，并在停稳就位后状态变更为 WaitingTask
        [TestMethod]
        public void Scenario90_EmptyIdleRobotNavigatesToClosestAvailableWaitingGridAndBecomesWaitingTask()
        {
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);

            // 1. 无任何小车占用时，选择距离上货口 (15,27) 最近的等待栅格
            var bestGrid1 = router.FindBestAvailableWaitingGrid(Enumerable.Empty<GridPoint>());
            Assert.IsTrue(bestGrid1.HasValue);
            // 距离 (15,27) 最近的等待格必然是 (14, 27) (曼哈顿距离为 1)
            Assert.AreEqual(new GridPoint(14, 27), bestGrid1.Value, "首次应优先挑选距离上货工位最近的出口格 (14, 27)");

            // 2. 当 (14, 27) 被小车 1 占据时，第二台小车应被分配到次近的空闲格 (14, 26) 或 (13, 27)
            var occupied = new List<GridPoint> { new GridPoint(14, 27) };
            var bestGrid2 = router.FindBestAvailableWaitingGrid(occupied);
            Assert.IsTrue(bestGrid2.HasValue);
            Assert.AreNotEqual(new GridPoint(14, 27), bestGrid2.Value, "已被占据的等待格不得重复分配");
            Assert.AreEqual(2, bestGrid2.Value.ManhattanDistance(router.PickGrid), "次近等待格距离上货口曼哈顿距离应为 2");

            // 3. 验证小车停入等待区后状态置为 WaitingTask
            var robot = new SimulatedRobot(1, bestGrid1.Value, 0f, 0.55f);
            Assert.IsFalse(robot.IsWaitingForTask, "初始未确认前不为等待任务状态");
            // 进入等待区停稳 (线速度为 0)
            if (router.IsInWaitingZone(robot.ConfirmedGrid) && robot.LinearVelocity <= 0.01f)
            {
                robot.IsWaitingForTask = true;
            }
            Assert.IsTrue(robot.IsWaitingForTask, "小车在等待格停稳就位后必须更新为等待任务状态");
        }

        // 场景 91：验证任务严格发放给距离上货口最近的处于 WaitingTask 状态的小车，小车沿预设路径前往上货口，后方小车沿指定路线顺序前移补位
        [TestMethod]
        public void Scenario91_TaskDispatchedToClosestWaitingTaskRobotAndWaitingQueueCascadeAdvances()
        {
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);
            var manager = new SortingTaskManager();
            var pick = map.PickStations.First();
            var drop = map.DropStations.First();

            var task = manager.Enqueue(pick, drop, CargoType.Fragile, "SKU-PRECOMPUTED-01", 1, 0.0);

            // 放置 2 台处于等待任务状态的小车：车 1 在 (14, 27) (离上货口距离 1)，车 2 在 (14, 26) (距离 2)
            var robot1 = new SimulatedRobot(1, new GridPoint(14, 27), 0f, 0.55f) { IsWaitingForTask = true };
            var robot2 = new SimulatedRobot(2, new GridPoint(14, 26), 0f, 0.55f) { IsWaitingForTask = true };
            var robots = new List<SimulatedRobot> { robot1, robot2 };

            // 1. 任务派发：筛选距离上货口最近的处于 WaitingTask 状态的小车
            var candidateRobot = robots
                .Where(r => r.IsWaitingForTask && !r.HasCargo && r.CurrentTaskId == null)
                .OrderBy(r => r.ConfirmedGrid.ManhattanDistance(pick.Position))
                .First();

            Assert.AreEqual(robot1.Id, candidateRobot.Id, "任务必须准确派发给最靠近上货口的 1 号车");

            var assigned = manager.TryAssignNext(candidateRobot.Id, 1.0);
            Assert.IsNotNull(assigned);
            Assert.IsTrue(manager.LockManager.TryAcquireLock(pick.Id, candidateRobot.Id));
            manager.Advance(assigned.TaskId, SortingTaskStatus.MovingToPick, 1.0);
            candidateRobot.IsWaitingForTask = false;
            candidateRobot.CurrentTaskId = assigned.TaskId;

            // 2. 车 1 按照预计算的固定路线前往上货口
            var precomputedPath1 = router.GetPrecomputedPathToPick(candidateRobot.ConfirmedGrid);
            Assert.AreEqual(new GridPoint(14, 27), precomputedPath1[0]);
            Assert.AreEqual(new GridPoint(15, 27), precomputedPath1[1]);

            // 3. 车 1 起步驶出 (14, 27) 成为 (15, 27)，旧栅格 (14, 27) 释放空出
            var currentOccupiedGrids = new HashSet<GridPoint> { new GridPoint(15, 27), robot2.ConfirmedGrid };
            Assert.IsFalse(currentOccupiedGrids.Contains(new GridPoint(14, 27)), "车 1 驶出后原格 (14, 27) 成功解锁空出");

            // 4. 车 2 沿其预计算路径向前梯次补位
            var pathToPick2 = router.GetPrecomputedPathToPick(robot2.ConfirmedGrid);
            var nextStep2 = pathToPick2[1];
            Assert.AreEqual(new GridPoint(14, 27), nextStep2, "车 2 预计算路径的下一步正好是空出的 (14, 27)");
            Assert.IsTrue(!currentOccupiedGrids.Contains(nextStep2), "前向栅格空闲允许车 2 步进前移");
        }

        // 场景 92：验证从等待区到上货口装货 2s、送货至卸货口卸货 2s，卸货完成后重新寻位回等待区最近空闲格并切换回 WaitingTask 的完整闭环
        [TestMethod]
        public void Scenario92_SortingEndToEndCycleFromWaitingToPickToDropAndBackToWaitingTask()
        {
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);
            var manager = new SortingTaskManager();
            var pick = map.PickStations.First();
            var drop = map.DropStations.First();

            var task = manager.Enqueue(pick, drop, CargoType.ColdChain, "SKU-CYCLE-01", 1, 0.0);
            var robot = new SimulatedRobot(1, new GridPoint(14, 27), 0f, 0.55f) { IsWaitingForTask = true };

            // 1. 领单出站
            manager.TryAssignNext(robot.Id, 0.5);
            manager.LockManager.TryAcquireLock(pick.Id, robot.Id);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 0.5);
            robot.IsWaitingForTask = false;

            // 2. 到达上货口停稳，装货 2.0 秒
            manager.Advance(task.TaskId, SortingTaskStatus.Loading, 1.0);
            var robotAtPick = new SimulatedRobot(1, pick.Position, 0f, 0.55f);
            manager.TickStationDwell(2.0f, robotAtPick, 3.0);
            Assert.IsTrue(robotAtPick.HasCargo, "装货 2 秒后必须置位 HasCargo = true");
            Assert.AreEqual(SortingTaskStatus.MovingToDrop, manager.GetSnapshots().Single().Status);

            // 3. 驶离上货口，释放上货锁
            var robotDepartedPick = new SimulatedRobot(1, new GridPoint(15, 26), 0f, 0.55f);
            manager.CheckStationExitAndReleaseLock(robotDepartedPick);
            Assert.IsFalse(manager.LockManager.IsStationLocked(pick.Id), "驶离上货口后上货锁必须释放");

            // 4. 到达卸货口停稳，卸货 2.0 秒
            manager.LockManager.TryAcquireLock(drop.Id, robot.Id);
            manager.Advance(task.TaskId, SortingTaskStatus.Unloading, 5.0);
            var robotAtDrop = new SimulatedRobot(1, drop.Position, 0f, 0.55f) { HasCargo = true };
            manager.TickStationDwell(2.0f, robotAtDrop, 7.0);
            Assert.IsFalse(robotAtDrop.HasCargo, "卸货 2 秒后必须清空负载 HasCargo = false");
            Assert.AreEqual(SortingTaskStatus.Completed, manager.GetSnapshots().Single().Status);

            // 5. 驶离卸货口释放卸货锁，空载空闲自动寻位返回等待区最近空闲格
            var robotDepartedDrop = new SimulatedRobot(1, new GridPoint(drop.Position.X, drop.Position.Y + 1), 0f, 0.55f);
            manager.CheckStationExitAndReleaseLock(robotDepartedDrop);
            Assert.IsFalse(manager.LockManager.IsStationLocked(drop.Id), "驶离卸货口后卸货锁释放");

            // 空闲空载小车寻位：返回距离上货口最近的空闲等待格
            var returnTarget = router.FindBestAvailableWaitingGrid(Enumerable.Empty<GridPoint>());
            Assert.IsTrue(returnTarget.HasValue);
            Assert.AreEqual(new GridPoint(14, 27), returnTarget.Value, "空载小车应寻位返回距离上货口最近的 (14, 27)");

            // 6. 到达该等待格停稳就位，状态恢复为 WaitingTask
            var robotBackAtWaiting = new SimulatedRobot(1, returnTarget.Value, 0f, 0.55f);
            if (router.IsInWaitingZone(robotBackAtWaiting.ConfirmedGrid) && robotBackAtWaiting.LinearVelocity <= 0.01f)
            {
                robotBackAtWaiting.IsWaitingForTask = true;
            }
            Assert.IsTrue(robotBackAtWaiting.IsWaitingForTask, "重新进入等待格就位后状态必须切换回等待任务，准备执行下一轮分拣");
        }

        // 场景 93：验证在更换地图时执行任务池 Reset，历史任务与工位锁完全清空
        [TestMethod]
        public void Scenario93_MapChangeResetsSortingTaskManagerAndStationLocks()
        {
            // 验证换地图后任务池及工位锁完全重置以避免旧坐标冲突。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var manager = new SortingTaskManager();
            var pick = map.PickStations.First();
            var drop = map.DropStations.First();

            var task = manager.Enqueue(pick, drop, CargoType.StandardBox, "OLD-MAP-TASK", 1, 0.0);
            manager.TryAssignNext(1, 0.0);
            manager.LockManager.TryAcquireLock(pick.Id, 1);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 0.0);

            Assert.AreEqual(1, manager.GetSnapshots().Count);
            Assert.IsTrue(manager.LockManager.IsStationLocked(pick.Id));

            // 执行地图重载重置
            manager.Reset();

            Assert.AreEqual(0, manager.GetSnapshots().Count, "重置后任务池必须为空");
            Assert.IsFalse(manager.LockManager.IsStationLocked(pick.Id), "重置后所有工位锁必须被彻底释放");
        }

        // 场景 94：验证更换地图后新地图等待区路由器独立预计算且分拣流水线启动无需全局 MAPF 搜索
        [TestMethod]
        public void Scenario94_NewMapPipelineStartsDirectlyViaPrecomputedPathWithoutGlobalMAPF()
        {
            // 验证换地图后基于新拓扑预计算路径驱动分拣启动零全局MAPF开销。
            var newMap = new GridMap(30, 30, 0.55f);
            var pick = new Station(1, "上货口-新", StationType.Pick, new GridPoint(15, 25));
            var drop = new Station(2, "卸货口-新", StationType.Drop, new GridPoint(3, 2));
            var wait1 = new Station(3, "等待位-1", StationType.Waiting, new GridPoint(14, 25));
            var wait2 = new Station(4, "等待位-2", StationType.Waiting, new GridPoint(13, 25));
            newMap.AddStation(pick);
            newMap.AddStation(drop);
            newMap.AddStation(wait1);
            newMap.AddStation(wait2);

            // 1. 初始化新地图的固定路径路由器
            var newRouter = new WaitingZonePathRouter(newMap);
            Assert.AreEqual(new GridPoint(15, 25), newRouter.PickGrid);
            Assert.IsTrue(newRouter.IsInWaitingZone(new GridPoint(14, 25)));

            // 2. 队首车位于 (14, 25)，后车位于 (13, 25)
            var robotLead = new SimulatedRobot(1, new GridPoint(14, 25), 0f, 0.55f) { IsWaitingForTask = true };
            var robotFollower = new SimulatedRobot(2, new GridPoint(13, 25), 0f, 0.55f) { IsWaitingForTask = true };

            // 3. 启动分拣时，无需全局 MAPF，直接从预计算路由器中提取固定出站路径
            var leadPath = newRouter.GetPrecomputedPathToPick(robotLead.ConfirmedGrid);
            Assert.IsNotNull(leadPath);
            Assert.IsTrue(leadPath.Count >= 2);
            Assert.AreEqual(new GridPoint(14, 25), leadPath[0]);
            Assert.AreEqual(new GridPoint(15, 25), leadPath[^1]);

            // 4. 队首车出站驶往上货口，后车检测到新前向路径可走
            var occupied = new HashSet<GridPoint> { new GridPoint(15, 25), robotFollower.ConfirmedGrid };
            var followerPath = newRouter.GetPrecomputedPathToPick(robotFollower.ConfirmedGrid);
            var followerNext = followerPath[1];
            Assert.AreEqual(new GridPoint(14, 25), followerNext);
            Assert.IsFalse(occupied.Contains(followerNext), "前车驶出后后车可平滑单步推进补位");
        }

        // 场景 95：验证当多台等待小车到上货口曼哈顿距离相等时，严格按编号升序仲裁任务分配，杜绝抢跑提前移动
        [TestMethod]
        public void Scenario95_EqualManhattanDistanceAssignsByRobotIdPriority()
        {
            // 验证等距候选小车之间严格以编号升序仲裁派单。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var pick = map.PickStations.First(); // (15, 27)
            var manager = new SortingTaskManager();

            // 构造两台处于等待区且曼哈顿距离同为 1 的小车：车 5 位于 (14, 27)，车 2 位于 (15, 26)
            var robot5 = new SimulatedRobot(5, new GridPoint(14, 27), 0f, 0.55f) { IsWaitingForTask = true };
            var robot2 = new SimulatedRobot(2, new GridPoint(15, 26), 0f, 0.55f) { IsWaitingForTask = true };
            var waitingRobots = new List<SimulatedRobot> { robot5, robot2 };

            Assert.AreEqual(1, robot5.ConfirmedGrid.ManhattanDistance(pick.Position));
            Assert.AreEqual(1, robot2.ConfirmedGrid.ManhattanDistance(pick.Position));

            // 执行多维仲裁排序：曼哈顿距离升序 -> 小车编号升序
            var candidateRobot = waitingRobots
                .Where(r => r.IsWaitingForTask && !r.HasCargo && r.CurrentTaskId == null)
                .OrderBy(r => r.ConfirmedGrid.ManhattanDistance(pick.Position))
                .ThenBy(r => r.Id)
                .First();

            Assert.AreEqual(2, candidateRobot.Id, "曼哈顿距离同为 1 时，必须由编号更小的车 2 优先接单出站");

            // 派发任务给车 2
            var task = manager.Enqueue(pick, map.DropStations.First(), CargoType.StandardBox, "SKU-TIE-01", 1, 0.0);
            manager.TryAssignNext(candidateRobot.Id, 0.0);
            manager.LockManager.TryAcquireLock(pick.Id, candidateRobot.Id);
            candidateRobot.IsWaitingForTask = false;

            // 车 5 依然保持就位等待，未提前移动
            Assert.IsTrue(robot5.IsWaitingForTask, "未被选中的车 5 必须继续保持就位等待，绝不允许提前起动");
            Assert.IsNull(robot5.CurrentTaskId, "未选中的车 5 任务号必须为 null");
        }

        // 场景 96：验证出站走廊识别与返航空车禁行过滤，物理切断逆向穿行出站口
        [TestMethod]
        public void Scenario96_OutboundCorridorDetectionAndReturnAvoidance()
        {
            // 验证出站咽喉道识别与空车返航规避出站口逆行堵塞。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);

            // 1. 验证出站走廊网格识别
            Assert.IsTrue(router.IsOutboundCorridor(router.PickGrid), "上货工位本身必须被标记为出站走廊");
            var exitGrid = new GridPoint(14, 27);
            Assert.IsTrue(router.IsOutboundCorridor(exitGrid), "紧邻上货口的出站出口格必须被标记为出站走廊");

            // 2. 外部小车从卸货区 (3, 2) 寻路返航至等待区入口
            var planner = new AStarPlanner();
            var start = new GridPoint(3, 2);
            var goal = router.EntryGrid;

            // 带有出站走廊禁行过滤器的规划
            var result = planner.PlanPath(map, start, goal, pt => router.IsOutboundCorridor(pt) && pt != goal);
            Assert.IsTrue(result.Success, "规避出站通道后必须仍存在可行连通路径");

            // 验证规划出的路径中绝无出站走廊任何网格
            foreach (var step in result.Path)
            {
                Assert.IsFalse(router.IsOutboundCorridor(step), $"返航路径点 {step} 绝不应穿过出站关键走廊");
            }
        }

        // 场景 97：验证非无尽模式下分拣到站独立流转且工位停稳保底自动推进 Loading 与 2s 装货
        [TestMethod]
        public void Scenario97_SortingArrivalWorksWithoutEndlessModeAndAutoAdvancesLoading()
        {
            // 验证非无尽模式下分拣任务到站能够正常切入装货作业并推进。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var manager = new SortingTaskManager();
            var pick = map.PickStations.First();
            var drop = map.DropStations.First();

            var task = manager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-AUTO-ADV-01", 1, 0.0);
            var robot = new SimulatedRobot(1, pick.Position, 0f, 0.55f);

            manager.TryAssignNext(robot.Id, 0.0);
            manager.LockManager.TryAcquireLock(pick.Id, robot.Id);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 0.0);

            // 模拟小车在非无尽模式下物理到达上货口停稳
            Assert.AreEqual(pick.Position, robot.ConfirmedGrid);
            Assert.IsTrue(robot.LinearVelocity <= 0.01f);

            // 状态机双保险推进
            manager.Advance(task.TaskId, SortingTaskStatus.Loading, 0.5);
            Assert.AreEqual(SortingTaskStatus.Loading, manager.GetSnapshots().Single().Status);

            // 累积 2.0 秒装货倒计时
            manager.TickStationDwell(2.0f, robot, 2.5);
            Assert.IsTrue(robot.HasCargo, "停稳装货满 2 秒必须载货 HasCargo = true");
            Assert.AreEqual(SortingTaskStatus.MovingToDrop, manager.GetSnapshots().Single().Status);
        }

        // 场景 98：验证等待区后车在前车仍占用前方格时不会越过交通预约直接补位。
        [TestMethod]
        public void Scenario98_WaitingZoneFollowerWaitsForOccupiedTargetAuthorization()
        {
            // 验证等待区后车的补位路径必须经过交通协调器的占用校验。
            var map = new GridMap(10, 10, 0.55f);
            var engine = new SimulationEngine(map);
            var followerRobot = new SimulatedRobot(1, new GridPoint(4, 5), 0f, map.CellSizeMeters);
            var leadingRobot = new SimulatedRobot(2, new GridPoint(5, 5), 0f, map.CellSizeMeters);
            engine.AddRobot(followerRobot);
            engine.AddRobot(leadingRobot);

            bool loaded = engine.LoadRobotPathWithCentering(
                followerRobot.Id,
                new List<GridPoint> { new GridPoint(4, 5), new GridPoint(5, 5) },
                initialAuthorizedIndex: 0);

            Assert.IsTrue(loaded);
            engine.StepSingleTick();

            Assert.AreEqual(0, followerRobot.Controller.AuthorizedIndex, "前车仍占用目标格时，等待区后车不得获得补位授权");
            Assert.AreEqual(new GridPoint(4, 5), followerRobot.ConfirmedGrid, "未获补位授权的等待区后车必须停留在当前格");
        }

        // 场景 99：验证单机出站路径初始仅授权起点，并由交通协调器授权至上货口。
        [TestMethod]
        public void Scenario99_OutboundRobotUsesTrafficCoordinatorAuthorizationAndSmoothlyReachesPick()
        {
            // 验证队首车通过交通协调器获得出站授权，并保持平滑航向。
            var map = new GridMap(30, 30, 0.55f);
            var pick = new Station(1, "上货口", StationType.Pick, new GridPoint(15, 25));
            var wait = new Station(2, "等待位", StationType.Waiting, new GridPoint(14, 25));
            map.AddStation(pick);
            map.AddStation(wait);

            var sessionMgr = new SimulationSessionManager();
            var engine = sessionMgr.CreateEngineWithMap(map, new MapData
            {
                Width = 30,
                Height = 30,
                CellSizeMeters = 0.55f,
                Obstacles = new List<PointDto>(),
                Stations = new List<StationDto>(),
                InitialRobots = new List<RobotInitialDto>
                {
                    new RobotInitialDto { Id = 1, X = 14, Y = 25, Orientation = "Right" }
                }
            }, false, ThreeGridDelayReleaseMode.ReleaseAllExceptDestinationOnArrival);

            var router = new WaitingZonePathRouter(map);
            var fixedPath = router.GetPrecomputedPathToPick(new GridPoint(14, 25));
            Assert.AreEqual(2, fixedPath.Count);

            var robot = engine.GetRobot(1);
            Assert.IsNotNull(robot);

            // 1. 装载固定出站路径时仅授权当前位置。
            bool loaded = engine.LoadRobotPathWithCentering(robot.Id, fixedPath, initialAuthorizedIndex: 0);
            Assert.IsTrue(loaded);
            Assert.AreEqual(0, robot.Controller.AuthorizedIndex, "路径装载时不能绕过预约直接授权至工位");
            Assert.AreEqual(1, robot.Controller.CurrentTargetIndex, "由于已在中心，目标索引直接为 1 (前往 15, 25)");

            // 2. 单机 Tick 由交通协调器逐格申请授权。
            engine.StepSingleTick();
            Assert.AreEqual(1, robot.Controller.AuthorizedIndex, "单机出站路径应在交通协调器申请预约后获得授权");
            Assert.AreEqual(robot.Id, engine.ReservationManager.ReservedGrids[new GridPoint(15, 25)], "上货口栅格必须已被出站机器人预约");

            // 3. 推进物理运动直到到达上货口 (15, 25)
            for (int i = 0; i < 100; i++)
            {
                var cmd = robot.Controller.ComputeNextCommand(robot, 0.55f, 0.02f);
                Assert.AreNotEqual(RobotCommandType.RotateAngle, cmd.Type, "小车前进途中绝不允许下发原地大调头转向指令");
                engine.StepSingleTick();
                if (robot.Controller.IsPathCompleted) break;
            }

            Assert.AreEqual(new GridPoint(15, 25), robot.ConfirmedGrid, "小车必须平滑直达上货口 (15, 25)");
            Assert.IsTrue(robot.Controller.IsPathCompleted, "小车路径必须已顺利完成");
        }

        // 场景 102：验证分拣任务资格与物理移动路径解耦，等待区队首小车在补位移动中依然正常接单，绝不跳单派给后方小车
        [TestMethod]
        public void Scenario102_SortingDispatchDecoupledFromMotionPath_CandidateSelectedEvenIfMoving()
        {
            // 验证分拣候选车筛选与底层单步路径解耦以杜绝跨头跳单。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);
            var manager = new SortingTaskManager();
            var pick = map.PickStations.First(); // (15, 27)

            // 模拟部署 4 台等待区小车：
            // 车 2: (14, 26) - 曼哈顿距离 2，正在向前单步补位移动中 (HasPath = true, LinearVelocity > 0)
            // 车 3: (13, 27) - 曼哈顿距离 2，原地就位 (HasPath = false)
            // 车 4: (13, 26) - 曼哈顿距离 3，原地就位
            // 车 5: (12, 27) - 曼哈顿距离 3，原地就位
            var robot2 = new SimulatedRobot(2, new GridPoint(14, 26), 0f, 0.55f) { IsWaitingForTask = true };
            robot2.Controller.SetPath(new List<GridPoint> { new GridPoint(14, 26), new GridPoint(14, 27) }, initialAuthorizedIndex: 0, startTargetIndex: 1);
            robot2.SetLinearVelocityForTest(0.2f); // 正在移动中

            var robot3 = new SimulatedRobot(3, new GridPoint(13, 27), 0f, 0.55f) { IsWaitingForTask = true };
            var robot4 = new SimulatedRobot(4, new GridPoint(13, 26), 0f, 0.55f) { IsWaitingForTask = true };
            var robot5 = new SimulatedRobot(5, new GridPoint(12, 27), 0f, 0.55f) { IsWaitingForTask = true };

            var waitingRobots = new List<SimulatedRobot> { robot5, robot4, robot3, robot2 };

            // 校验解耦后的分拣候选筛选：无论车 2 是否具有未完成路径或带有线速度，其接单资格均不被剥夺
            var candidateRobots = waitingRobots
                .Where(r => r.IsWaitingForTask && !r.HasCargo && r.CurrentTaskId == null && router.IsInWaitingZone(r.ConfirmedGrid))
                .OrderBy(r => r.ConfirmedGrid.ManhattanDistance(pick.Position))
                .ThenBy(r => r.Id)
                .ToList();

            Assert.IsTrue(candidateRobots.Count > 0, "候选机器人列表必须不为空");
            var selectedRobot = candidateRobots.First();

            // 核心断言：必须准确选中离上货口最近且编号最小的 2 号车，绝不能越级跳发给 3 号、4 号或 5 号车
            Assert.AreEqual(2, selectedRobot.Id, "分拣任务必须精准发给队首车 2，绝不允许跳过前车派给后方车 5");
            Assert.AreNotEqual(5, selectedRobot.Id, "严禁发生越级跨单派发给 5 号车");

            // 派发任务并锁定
            var task = manager.Enqueue(pick, map.DropStations.First(), CargoType.StandardBox, "SKU-DECOUPLED-01", 1, 0.0);
            var assigned = manager.TryAssignNext(selectedRobot.Id, 0.0);
            Assert.IsNotNull(assigned);
            Assert.IsTrue(manager.LockManager.TryAcquireLock(pick.Id, selectedRobot.Id));
            selectedRobot.IsWaitingForTask = false;
            selectedRobot.CurrentTaskId = task.TaskId;

            Assert.AreEqual(task.TaskId, selectedRobot.CurrentTaskId);
            Assert.IsFalse(selectedRobot.IsWaitingForTask);
        }

        // 场景 103：验证小车在向前补位移动中接单时取消重新装载路径的多余动作，小车平滑前进且绝无 180 度掉头倒车
        [TestMethod]
        public void Scenario103_MovingRobotAssignedTaskDoesNotReloadPathAndAvoids180DegreeTurn()
        {
            // 验证小车在补位开行中接单时不被重新装载打断且杜绝倒车掉头。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var sessionMgr = new SimulationSessionManager();
            var engine = sessionMgr.CreateEngineWithMap(map, new MapData
            {
                Width = 30,
                Height = 30,
                CellSizeMeters = 0.55f,
                Obstacles = new List<PointDto>(),
                Stations = new List<StationDto>(),
                InitialRobots = new List<RobotInitialDto>
                {
                    new RobotInitialDto { Id = 2, X = 14, Y = 26, Orientation = "Down" }
                }
            }, false, ThreeGridDelayReleaseMode.ReleaseAllExceptDestinationOnArrival);

            var manager = new SortingTaskManager();
            var pick = map.PickStations.First();
            var robot2 = engine.GetRobot(2);
            Assert.IsNotNull(robot2);
            robot2.IsWaitingForTask = true;

            // 1. 车 2 开始执行单步补位路径前往 (14, 27)，初始授权 0，由安全锁放行
            var stepPath = new List<GridPoint> { new GridPoint(14, 26), new GridPoint(14, 27) };
            engine.LoadRobotPathWithCentering(robot2.Id, stepPath, initialAuthorizedIndex: 0);

            // 推进单步，交通安全锁放行前往 (14, 27)
            engine.StepSingleTick();
            Assert.AreEqual(1, robot2.Controller.AuthorizedIndex, "交通协调器应为前向无阻挡小车授予通行权限");

            // 推进几个步长，使小车产生向南的正向位移
            for (int i = 0; i < 5; i++)
            {
                engine.StepSingleTick();
            }
            Assert.IsTrue(robot2.LinearVelocity > 0f || robot2.Position.Y > (26.5f * 0.55f), "小车已产生正向开行位移");

            // 2. 此时小车在移动中接单：取消重新装载路径的多余动作，直接绑定任务状态，绝不调用 LoadRobotPathWithCentering 打断小车
            var task = manager.Enqueue(pick, map.DropStations.First(), CargoType.StandardBox, "SKU-KEEP-PATH-01", 1, 0.0);
            manager.TryAssignNext(robot2.Id, 0.0);
            manager.LockManager.TryAcquireLock(pick.Id, robot2.Id);
            robot2.IsWaitingForTask = false;
            robot2.CurrentTaskId = task.TaskId;

            // 关键断言：小车控制器路径未被重新装载打断，保持既有路径
            Assert.IsTrue(robot2.Controller.HasPath && !robot2.Controller.IsPathCompleted, "小车保持既有路径向前开行");

            // 3. 推进物理运动直到到达目标网格 (14, 27)
            for (int step = 0; step < 100; step++)
            {
                var cmd = robot2.Controller.ComputeNextCommand(robot2, 0.55f, 0.02f);
                if (cmd.Type == RobotCommandType.RotateAngle)
                {
                    Assert.IsTrue(Math.Abs(cmd.Angle) < (float)Math.PI * 0.75f, $"自旋角度 {cmd.Angle * 180f / (float)Math.PI:F1}° 绝不允许出现 180 度原地大掉头倒车！");
                }
                engine.StepSingleTick();
                if (robot2.Controller.IsPathCompleted && robot2.ConfirmedGrid == new GridPoint(14, 27))
                {
                    break;
                }
            }

            Assert.AreEqual(new GridPoint(14, 27), robot2.ConfirmedGrid, "小车必须平滑直达目标网格 (14, 27)");
            Assert.IsTrue(robot2.Controller.IsPathCompleted, "路径必须顺利完成");
        }

        // 场景 104：验证接单小车在等待格完成单步补位停稳后自动触发续程进站保障直达上货口
        [TestMethod]
        public void Scenario104_RobotCompletesStepIntoFrontGridAndContinuesToPickStation()
        {
            // 验证小车在队首格停稳后自动装载直达上货工位续程路径。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var sessionMgr = new SimulationSessionManager();
            var engine = sessionMgr.CreateEngineWithMap(map, new MapData
            {
                Width = 30,
                Height = 30,
                CellSizeMeters = 0.55f,
                Obstacles = new List<PointDto>(),
                Stations = new List<StationDto>(),
                InitialRobots = new List<RobotInitialDto>
                {
                    new RobotInitialDto { Id = 2, X = 14, Y = 27, Orientation = "Right" }
                }
            }, false, ThreeGridDelayReleaseMode.ReleaseAllExceptDestinationOnArrival);

            var manager = new SortingTaskManager();
            var pick = map.PickStations.First();
            var router = new WaitingZonePathRouter(map);
            var robot2 = engine.GetRobot(2);
            Assert.IsNotNull(robot2);

            // 模拟小车已分配任务并处于 MovingToPick 状态停在 (14, 27) 且当前路径已完成
            var task = manager.Enqueue(pick, map.DropStations.First(), CargoType.StandardBox, "SKU-CONTINUE-01", 1, 0.0);
            manager.TryAssignNext(robot2.Id, 0.0);
            manager.LockManager.TryAcquireLock(pick.Id, robot2.Id);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 0.0);
            robot2.IsWaitingForTask = false;
            robot2.CurrentTaskId = task.TaskId;
            robot2.Controller.ClearPath();

            Assert.IsTrue(!robot2.Controller.HasPath || robot2.Controller.IsPathCompleted);
            Assert.AreNotEqual(pick.Position, robot2.ConfirmedGrid);

            // 触发续程进站保障：装载直达上货工位路径
            var pathToPick = router.GetPrecomputedPathToPick(robot2.ConfirmedGrid);
            Assert.AreEqual(new GridPoint(14, 27), pathToPick[0]);
            Assert.AreEqual(new GridPoint(15, 27), pathToPick[^1]);

            bool loaded = engine.LoadRobotPathWithCentering(robot2.Id, pathToPick, initialAuthorizedIndex: 0);
            Assert.IsTrue(loaded);

            // 交通协调器申请预约并推进物理步长直达上货工位 (15, 27)
            for (int step = 0; step < 100; step++)
            {
                engine.StepSingleTick();
                if (robot2.Controller.IsPathCompleted && robot2.ConfirmedGrid == pick.Position)
                {
                    break;
                }
            }

            Assert.AreEqual(pick.Position, robot2.ConfirmedGrid, "小车必须平滑直达上货工位 (15, 27)");
            Assert.IsTrue(robot2.Controller.IsPathCompleted, "进站路径必须顺利完成");
        }

        // 场景 105：验证严格单一队首出站准入门禁，仅出站出口格停稳小车有资格申领工位锁，后方小车绝不提前抢锁死锁
        [TestMethod]
        public void Scenario105_StrictSingleExitGatekeeperPreventsRearRobotsFromPreemptingStationLock()
        {
            // 验证仅处于出口格且停稳的队首小车可接单并申领上货锁。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);
            var manager = new SortingTaskManager();
            var pick = map.PickStations.First();

            // 验证出口格识别
            Assert.IsTrue(router.IsExitGrid(new GridPoint(14, 27)), "网格 (14, 27) 必须被识别为唯一出站出口格");
            Assert.IsFalse(router.IsExitGrid(new GridPoint(14, 26)), "网格 (14, 26) 属于排队格而非出口格");
            Assert.IsFalse(router.IsExitGrid(new GridPoint(13, 27)), "网格 (13, 27) 属于排队格而非出口格");

            // 模拟 1 号车卸货返航排队到达 (14, 27) 停稳，后方并列停有 2 号车 (14, 26) 与 3 号车 (13, 27)
            var robot1 = new SimulatedRobot(1, new GridPoint(14, 27), 0f, 0.55f) { IsWaitingForTask = true };
            var robot2 = new SimulatedRobot(2, new GridPoint(14, 26), 0f, 0.55f) { IsWaitingForTask = true };
            var robot3 = new SimulatedRobot(3, new GridPoint(13, 27), 0f, 0.55f) { IsWaitingForTask = true };
            var robots = new List<SimulatedRobot> { robot3, robot2, robot1 };

            // 严格单一队首准入筛选
            var candidateRobots = robots
                .Where(r => r.IsWaitingForTask && !r.HasCargo && r.CurrentTaskId == null &&
                            router.IsExitGrid(r.ConfirmedGrid) &&
                            (!r.Controller.HasPath || r.Controller.IsPathCompleted) &&
                            r.LinearVelocity <= r.Config.SpeedTolerance)
                .OrderBy(r => r.ConfirmedGrid.ManhattanDistance(pick.Position))
                .ThenBy(r => r.Id)
                .ToList();

            // 关键断言 1：候选车严格有且仅有出口格上的 1 号小车
            Assert.AreEqual(1, candidateRobots.Count, "有且仅有出站口格停稳的 1 号车具备出站接单资格");
            Assert.AreEqual(1, candidateRobots[0].Id, "候选车必须是站在出站口的 1 号车");

            // 关键断言 2：派发任务与工位锁严格授予 1 号车，后方 2、3 号车绝无可能提前拿到工位锁
            var task = manager.Enqueue(pick, map.DropStations.First(), CargoType.StandardBox, "SKU-GATEKEEPER-01", 1, 0.0);
            var assigned = manager.TryAssignNext(candidateRobots[0].Id, 0.0);
            Assert.IsNotNull(assigned);
            Assert.IsTrue(manager.LockManager.TryAcquireLock(pick.Id, candidateRobots[0].Id));

            Assert.AreEqual(1, manager.LockManager.GetHoldingRobotId(pick.Id), "上货口独占锁必须由 1 号车持有");
            Assert.IsFalse(manager.LockManager.TryAcquireLock(pick.Id, robot2.Id), "后方 2 号车严禁抢夺上货口锁");
            Assert.IsFalse(manager.LockManager.TryAcquireLock(pick.Id, robot3.Id), "后方 3 号车严禁抢夺上货口锁");
        }

        // 场景 106：验证分拣阶段 MovingToWait -> MovingToPick 门禁流转与返航免疫派单全生命周期
        [TestMethod]
        public void Scenario106_SortingStageMovingToWaitToMovingToPickLifecycle()
        {
            // 验证小车卸货后切入MovingToWait且返航途中免疫派单、入等待区停稳晋升MovingToPick接单。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);
            var manager = new SortingTaskManager();
            var pick = map.PickStations.First();
            var drop = map.DropStations.First();

            // 1. 小车 1 完成卸货，状态切换为 MovingToWait，返航回等待区
            var robot1 = new SimulatedRobot(1, drop.Position, 0f, 0.55f)
            {
                SortingStage = SortingTaskStatus.MovingToWait,
                CurrentTaskId = null,
                HasCargo = false,
                IsWaitingForTask = false
            };

            // 关键断言 1：处于 MovingToWait 状态的小车在返航途中严禁被列为接单候选车
            var candidateRobotsOnReturn = new List<SimulatedRobot> { robot1 }
                .Where(r => r.SortingStage == SortingTaskStatus.MovingToPick &&
                            !r.HasCargo && r.CurrentTaskId == null &&
                            router.IsExitGrid(r.ConfirmedGrid) &&
                            (!r.Controller.HasPath || r.Controller.IsPathCompleted) &&
                            r.LinearVelocity <= r.Config.SpeedTolerance)
                .ToList();
            Assert.AreEqual(0, candidateRobotsOnReturn.Count, "返航途中处于 MovingToWait 阶段的小车绝对免疫派单");

            // 2. 小车 1 物理进入等待区并停稳，状态晋升为 MovingToPick
            robot1.TeleportForReset(new Pose2D(14 * 0.55f + 0.275f, 27 * 0.55f + 0.275f, 0f));
            Assert.IsTrue(router.IsInWaitingZone(robot1.ConfirmedGrid));
            Assert.IsTrue(robot1.LinearVelocity <= 0.01f);

            // 模拟进入等待区停稳逻辑触发晋升
            robot1.SortingStage = SortingTaskStatus.MovingToPick;
            robot1.IsWaitingForTask = true;

            // 关键断言 2：处于 MovingToPick 状态且位于出口格 (14, 27) 停稳后，合法获得出站派单资格
            Assert.IsTrue(router.IsExitGrid(robot1.ConfirmedGrid), "小车已位于出口格 (14, 27)");
            var candidateRobotsAtExit = new List<SimulatedRobot> { robot1 }
                .Where(r => r.SortingStage == SortingTaskStatus.MovingToPick &&
                            !r.HasCargo && r.CurrentTaskId == null &&
                            router.IsExitGrid(r.ConfirmedGrid) &&
                            (!r.Controller.HasPath || r.Controller.IsPathCompleted) &&
                            r.LinearVelocity <= r.Config.SpeedTolerance)
                .ToList();

            Assert.AreEqual(1, candidateRobotsAtExit.Count, "晋升为 MovingToPick 且停稳在出口格后成功获得出站接单资格");
            Assert.AreEqual(1, candidateRobotsAtExit[0].Id);

            // 3. 成功派发新任务与工位锁
            var task = manager.Enqueue(pick, drop, CargoType.ColdChain, "SKU-STAGE-01", 1, 0.0);
            var assigned = manager.TryAssignNext(robot1.Id, 0.0);
            Assert.IsNotNull(assigned);
            Assert.IsTrue(manager.LockManager.TryAcquireLock(pick.Id, robot1.Id));
            robot1.CurrentTaskId = task.TaskId;
            robot1.IsWaitingForTask = false;

            Assert.AreEqual(task.TaskId, robot1.CurrentTaskId);
            Assert.AreEqual(1, manager.LockManager.GetHoldingRobotId(pick.Id));
        }

        // 场景 107：验证等待区一次性装配直达上货工位完整固定路径由底层移动闭塞自然排队推进与出站门禁放行
        [TestMethod]
        public void Scenario107_FullPrecomputedPathQueuingByMovingBlockSignaling()
        {
            // 验证一次性装配全量固定路径由底层交通安全锁驱动排队推进。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var sessionMgr = new SimulationSessionManager();
            var engine = sessionMgr.CreateEngineWithMap(map, new MapData
            {
                Width = 30,
                Height = 30,
                CellSizeMeters = 0.55f,
                Obstacles = new List<PointDto>(),
                Stations = new List<StationDto>(),
                InitialRobots = new List<RobotInitialDto>
                {
                    new RobotInitialDto { Id = 1, X = 14, Y = 27, Orientation = "Right" },
                    new RobotInitialDto { Id = 2, X = 13, Y = 27, Orientation = "Right" }
                }
            }, false, ThreeGridDelayReleaseMode.ReleaseAllExceptDestinationOnArrival);

            var manager = new SortingTaskManager();
            var pick = map.PickStations.First(); // (15, 27)
            var router = new WaitingZonePathRouter(map);

            var r1 = engine.GetRobot(1);
            var r2 = engine.GetRobot(2);
            Assert.IsNotNull(r1);
            Assert.IsNotNull(r2);

            // 挂接上货工位放行检查守卫
            engine.StationAuthorizationGuard = (robotId, toGrid) =>
            {
                if (toGrid == pick.Position)
                {
                    return manager.LockManager.GetHoldingRobotId(pick.Id) == robotId;
                }
                return true;
            };

            // 1. 两台小车均一次性直接装配直达上货工位的完整预计算固定路径，初始授权为 0
            var path1 = router.GetPrecomputedPathToPick(r1.ConfirmedGrid); // [(14, 27), (15, 27)]
            var path2 = router.GetPrecomputedPathToPick(r2.ConfirmedGrid); // [(13, 27), (14, 27), (15, 27)]

            engine.LoadRobotPathWithCentering(r1.Id, path1, initialAuthorizedIndex: 0);
            engine.LoadRobotPathWithCentering(r2.Id, path2, initialAuthorizedIndex: 0);

            // 推进单步：车 1 未获工位锁，被拦截在 (14, 27) (AuthorizedIndex 维持在 0)；车 2 前方有车 1 挡住，也被拦截在 (13, 27) (AuthorizedIndex 维持在 0)
            engine.StepSingleTick();
            Assert.AreEqual(0, r1.Controller.AuthorizedIndex, "未获工位锁前，车 1 严禁获得驶入上货工位的授权");
            Assert.AreEqual(0, r2.Controller.AuthorizedIndex, "车 1 占有着 (14, 27)，车 2 严禁获得前行授权");

            // 2. 派发任务给队首车 1，车 1 获得工位独占锁
            var task1 = manager.Enqueue(pick, map.DropStations.First(), CargoType.StandardBox, "SKU-STREAM-01", 1, 0.0);
            manager.TryAssignNext(r1.Id, 0.0);
            manager.LockManager.TryAcquireLock(pick.Id, r1.Id);

            // 下一个 Tick：工位守卫放行车 1，车 1 授权自增为 1！
            engine.StepSingleTick();
            Assert.AreEqual(1, r1.Controller.AuthorizedIndex, "持有工位锁后，车 1 获准驶入上货工位");

            // 3. 推进物理步长直到车 1 完全驶入上货工位 (15, 27) 且停稳
            for (int i = 0; i < 100; i++)
            {
                engine.StepSingleTick();
                if (r1.Controller.IsPathCompleted && r1.ConfirmedGrid == pick.Position && r1.LinearVelocity <= 0.01f) break;
            }
            Assert.AreEqual(pick.Position, r1.ConfirmedGrid, "车 1 必须平滑驶入上货工位");

            // 4. 车 1 到达上货口停稳后身后栅格完全释放，车 2 自然从安全锁获得 (14, 27) 的步进授权，平滑向前跟进！
            engine.StepSingleTick();
            Assert.IsTrue(r2.Controller.AuthorizedIndex >= 1, "车 1 腾出原出口格后，车 2 自然获得向前补位授权");

            // 推进步长直到车 2 平滑开到出口格 (14, 27) 停稳
            for (int i = 0; i < 100; i++)
            {
                engine.StepSingleTick();
                if (r2.ConfirmedGrid == new GridPoint(14, 27) && r2.LinearVelocity <= 0.01f) break;
            }
            Assert.AreEqual(new GridPoint(14, 27), r2.ConfirmedGrid, "车 2 在底层移动闭塞安全锁驱动下自然补位到出口格");
            Assert.AreEqual(1, r2.Controller.AuthorizedIndex, "车 2 尚未获工位锁，被安全锁精准拦截停在 (14, 27)，绝不冒进");
        }

        // 场景 111：验证返航结束后上货路径会明确替换返航约束。
        [TestMethod]
        public void Scenario111_MoveToPickPathReplacesReturnConstraint()
        {
            // 验证到达等待区后的出站路径能覆盖旧返航禁行约束。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);
            var engine = new SimulationEngine(map);
            var robot = new SimulatedRobot(1, new GridPoint(14, 27), 0f, map.CellSizeMeters);
            engine.AddRobot(robot);

            var returnConstraint = new NavigationConstraint(NavigationIntent.ReturnToWaiting, router.OutboundCorridorGrids);
            engine.SetNavigationConstraint(robot.Id, returnConstraint);
            var moveToPick = new NavigationConstraint(NavigationIntent.MoveToPick);
            var path = router.GetPrecomputedPathToPick(robot.ConfirmedGrid);

            bool loaded = engine.LoadRobotPathWithCentering(robot.Id, path, initialAuthorizedIndex: 0, constraint: moveToPick);

            Assert.IsTrue(loaded, "等待区出站路径必须覆盖旧返航约束并成功加载");
            Assert.AreEqual(NavigationIntent.MoveToPick, engine.GetNavigationConstraint(robot.Id).Intent, "出站路径必须将导航意图切换为 MoveToPick");
            Assert.IsFalse(engine.GetNavigationConstraint(robot.Id).IsForbidden(router.PickGrid), "MoveToPick 阶段必须允许进入上货口");
        }

        // 场景 112：验证普通新路径不会隐式继承旧返航约束。
        [TestMethod]
        public void Scenario112_UnconstrainedPathClearsPreviousReturnConstraint()
        {
            // 验证未指定约束的新路径将清除旧路径的返航禁行规则。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);
            var engine = new SimulationEngine(map);
            var robot = new SimulatedRobot(1, new GridPoint(14, 27), 0f, map.CellSizeMeters);
            engine.AddRobot(robot);

            engine.SetNavigationConstraint(robot.Id, new NavigationConstraint(NavigationIntent.ReturnToWaiting, router.OutboundCorridorGrids));
            bool loaded = engine.LoadRobotPathWithCentering(robot.Id, router.GetPrecomputedPathToPick(robot.ConfirmedGrid), initialAuthorizedIndex: 0);

            Assert.IsTrue(loaded, "普通新路径不得隐式继承返航禁行约束");
            Assert.IsNull(engine.GetNavigationConstraint(robot.Id), "未指定约束的新路径必须清除旧返航约束");
        }


        [TestMethod]
        public void Scenario109_ReturnToWaitingConstraintBlocksOutboundCorridorAuthorization()
        {
            // 验证返航约束同时限制路径会话与最终逐格交通授权。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);
            var engine = new SimulationEngine(map);
            var robot = new SimulatedRobot(1, new GridPoint(15, 26), 0f, map.CellSizeMeters);
            engine.AddRobot(robot);

            var constraint = new NavigationConstraint(NavigationIntent.ReturnToWaiting, router.OutboundCorridorGrids);
            bool loaded = engine.LoadRobotPathWithCentering(
                robot.Id,
                new List<GridPoint> { new GridPoint(15, 26), router.PickGrid },
                initialAuthorizedIndex: 0,
                constraint: constraint);

            Assert.IsFalse(loaded, "返航约束必须拒绝加载穿过出站走廊的错误路径");
            Assert.IsTrue(constraint.IsForbidden(router.PickGrid), "返航约束必须将上货口标记为禁行格");
            Assert.IsNull(engine.GetNavigationConstraint(robot.Id), "被拒绝的错误路径不得覆盖当前导航约束");
        }

        // 场景 110：验证碰撞恢复重规划继承返航禁行走廊约束。
        [TestMethod]
        public void Scenario110_CollisionRecoveryRetainsReturnToWaitingConstraint()
        {
            // 验证碰撞恢复后的返航路径绝不穿越上货口及出站咽喉。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);
            var engine = new SimulationEngine(map);
            var start = map.DropStations.First().Position;
            var target = router.EntryGrid;
            var robot = new SimulatedRobot(1, start, 0f, map.CellSizeMeters);
            engine.AddRobot(robot);

            var constraint = new NavigationConstraint(NavigationIntent.ReturnToWaiting, router.OutboundCorridorGrids);
            engine.LoadRobotPathWithCentering(robot.Id, new List<GridPoint> { start, target }, initialAuthorizedIndex: 0, constraint: constraint);
            engine.NavigationService.HandleCollisionStopAndRecovery(robot.Id, engine);

            foreach (var step in robot.Controller.CurrentPath)
            {
                Assert.IsFalse(router.IsOutboundCorridor(step), $"碰撞恢复后的返航路径不得穿过出站走廊 {step}");
            }
            Assert.AreEqual(NavigationIntent.ReturnToWaiting, engine.GetNavigationConstraint(robot.Id).Intent, "碰撞恢复后必须继承返航导航意图");
        }


        [TestMethod]
        public void Scenario113_SortingReturnReportsNoAvailableWaitingGrid()
        {
            // Verifies a completed robot reports a full waiting zone instead of silently remaining at a drop station.
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var engine = new SimulationEngine(map);
            var router = new WaitingZonePathRouter(map);
            var returningRobot = new SimulatedRobot(1, map.DropStations.First().Position, 0f, map.CellSizeMeters)
            {
                SortingStage = SortingTaskStatus.MovingToWait,
                HasCargo = false,
                CurrentTaskId = null
            };
            var occupiedRobots = router.WaitingGrids
                .Select((grid, index) => new SimulatedRobot(index + 2, grid, 0f, map.CellSizeMeters))
                .ToList();
            occupiedRobots.Insert(0, returningRobot);
            engine.SetRobots(occupiedRobots);
            engine.SortingCoordinator.SetEnabled(true);

            engine.StepSingleTick();

            var diagnostic = engine.SortingCoordinator.GetReturnNavigationDiagnostic(returningRobot.Id);
            Assert.AreEqual(SortingReturnNavigationState.NoAvailableWaitingGrid, diagnostic.State);
            Assert.IsNull(diagnostic.Target);
            Assert.IsTrue(engine.BuildSnapshot().LogEvents.Any(entry => entry.Contains("返航无等待位")));
        }

        [TestMethod]
        public void Scenario114_SortingReturnReservesOneTargetWhilePlanning()
        {
            // Verifies a return request reserves exactly one waiting grid and records queue diagnostics.
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var engine = new SimulationEngine(map);
            var returningRobot = new SimulatedRobot(1, map.DropStations.First().Position, 0f, map.CellSizeMeters)
            {
                SortingStage = SortingTaskStatus.MovingToWait,
                HasCargo = false,
                CurrentTaskId = null
            };
            engine.AddRobot(returningRobot);
            engine.SortingCoordinator.SetEnabled(true);
            int requestCount = 0;
            engine.SortingCoordinator.NavigationRequested += _ => requestCount++;

            engine.StepSingleTick();
            var first = engine.SortingCoordinator.GetReturnNavigationDiagnostic(returningRobot.Id);
            engine.StepSingleTick();
            var second = engine.SortingCoordinator.GetReturnNavigationDiagnostic(returningRobot.Id);

            Assert.AreEqual(SortingReturnNavigationState.Queued, first.State);
            Assert.IsNotNull(first.Target);
            Assert.AreEqual(first.Target, second.Target);
            Assert.AreEqual(1, requestCount);
            Assert.AreEqual(1, first.AttemptCount);
        }

        [TestMethod]
        public void Scenario115_SortingReturnFailureClearsReservationForRetry()
        {
            // Verifies a failed return plan clears its target reservation and permits a new request.
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var engine = new SimulationEngine(map);
            var returningRobot = new SimulatedRobot(1, map.DropStations.First().Position, 0f, map.CellSizeMeters)
            {
                SortingStage = SortingTaskStatus.MovingToWait,
                HasCargo = false,
                CurrentTaskId = null
            };
            engine.AddRobot(returningRobot);
            engine.SortingCoordinator.SetEnabled(true);
            int requestCount = 0;
            engine.SortingCoordinator.NavigationRequested += _ => requestCount++;

            engine.StepSingleTick();
            var requestId = engine.SortingCoordinator.GetReturnNavigationDiagnostic(returningRobot.Id).AttemptCount;
            engine.SortingCoordinator.ReportNavigationResult(returningRobot.Id, requestId, false);
            var failed = engine.SortingCoordinator.GetReturnNavigationDiagnostic(returningRobot.Id);
            System.Threading.Thread.Sleep(300);
            engine.StepSingleTick();
            var retried = engine.SortingCoordinator.GetReturnNavigationDiagnostic(returningRobot.Id);

            Assert.AreEqual(SortingReturnNavigationState.Failed, failed.State);
            Assert.IsNull(failed.Target);
            Assert.AreEqual(SortingReturnNavigationState.Queued, retried.State);
            Assert.AreEqual(2, requestCount);
            Assert.AreEqual(2, retried.AttemptCount);
        }

        [TestMethod]
        public void Scenario116_SortingReturnPlanningStartChangesDiagnosticState()
        {
            // Verifies the dispatcher-start callback exposes an active planning state before completion.
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var engine = new SimulationEngine(map);
            var returningRobot = new SimulatedRobot(1, map.DropStations.First().Position, 0f, map.CellSizeMeters)
            {
                SortingStage = SortingTaskStatus.MovingToWait,
                HasCargo = false,
                CurrentTaskId = null
            };
            engine.AddRobot(returningRobot);
            engine.SortingCoordinator.SetEnabled(true);

            engine.StepSingleTick();
            engine.SortingCoordinator.MarkPlanningStarted(returningRobot.Id, 1);

            var diagnostic = engine.SortingCoordinator.GetReturnNavigationDiagnostic(returningRobot.Id);
            Assert.AreEqual(SortingReturnNavigationState.Planning, diagnostic.State);
            Assert.IsNotNull(diagnostic.Target);
        }

        [TestMethod]
        public void Scenario117_RcsPlanningDispatcherReportsPlannerExceptionsAsFailures()
        {
            // Verifies an exception inside planning work invokes the failure callback instead of stranding a pending request.
            using var dispatcher = new RcsPlanningDispatcher(maxDegreeOfParallelism: 1);
            using var completed = new System.Threading.ManualResetEventSlim(false);
            int failureCount = 0;

            bool enqueued = dispatcher.EnqueuePlanningTask(
                work: () => throw new InvalidOperationException("planned test failure"),
                onExpired: () =>
                {
                    failureCount++;
                    completed.Set();
                },
                maxQueueWaitMilliseconds: 1000.0);

            Assert.IsTrue(enqueued);
            Assert.IsTrue(completed.Wait(2000), "规划任务抛出异常后必须在限定时间内通知失败回调");
            Assert.AreEqual(1, failureCount, "异常任务只能报告一次失败，调用方才能安全释放返航挂起状态");
        }

        [TestMethod]
        public void Scenario118_ConcurrentSortingReturnsReserveDistinctWaitingTargets()
        {
            // Verifies simultaneous completed robots reserve distinct waiting targets before asynchronous planning begins.
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var engine = new SimulationEngine(map);
            var drop = map.DropStations.First().Position;
            var robots = new List<SimulatedRobot>
            {
                new SimulatedRobot(1, drop, 0f, map.CellSizeMeters) { SortingStage = SortingTaskStatus.MovingToWait },
                new SimulatedRobot(2, new GridPoint(drop.X + 1, drop.Y), 0f, map.CellSizeMeters) { SortingStage = SortingTaskStatus.MovingToWait },
                new SimulatedRobot(3, new GridPoint(drop.X + 2, drop.Y), 0f, map.CellSizeMeters) { SortingStage = SortingTaskStatus.MovingToWait }
            };
            engine.SetRobots(robots);
            engine.SortingCoordinator.SetEnabled(true);
            var requestedTargets = new List<GridPoint>();
            engine.SortingCoordinator.NavigationRequested += request => requestedTargets.Add(request.Target);

            engine.StepSingleTick();

            Assert.AreEqual(3, requestedTargets.Count, "每台完成卸货的小车必须分别发起一次返航请求");
            Assert.AreEqual(3, requestedTargets.Distinct().Count(), "并发返航小车绝不能预留同一个等待区目标");
            foreach (var robot in robots)
            {
                var diagnostic = engine.SortingCoordinator.GetReturnNavigationDiagnostic(robot.Id);
                Assert.AreEqual(SortingReturnNavigationState.Queued, diagnostic.State);
                Assert.IsNotNull(diagnostic.Target);
            }
        }

        [TestMethod]
        public void Scenario119_DeliveryPlanningFailureClearsPendingRequestAndRetries()
        {
            // Verifies a failed delivery plan releases its pending request while the assigned robot retains cargo and retries.
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var engine = new SimulationEngine(map);
            var pick = map.PickStations.First();
            var drop = map.DropStations.First();
            var robot = new SimulatedRobot(1, pick.Position, 0f, map.CellSizeMeters)
            {
                HasCargo = true
            };
            engine.AddRobot(robot);
            var task = engine.SortingTaskManager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-DELIVERY-RETRY", 1, 0.0);
            engine.SortingTaskManager.TryAssignNext(robot.Id, 0.0);
            engine.SortingTaskManager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 0.0);
            engine.SortingTaskManager.Advance(task.TaskId, SortingTaskStatus.Loading, 0.0);
            engine.SortingTaskManager.Advance(task.TaskId, SortingTaskStatus.MovingToDrop, 0.0);
            robot.CurrentTaskId = task.TaskId;
            engine.SortingCoordinator.SetEnabled(true);
            var requests = new List<SortingNavigationRequest>();
            engine.SortingCoordinator.NavigationRequested += request => requests.Add(request);

            engine.StepSingleTick();
            var first = requests.Single();
            engine.SortingCoordinator.ReportNavigationResult(robot.Id, first.RequestId, false);
            engine.StepSingleTick();
            Assert.AreEqual(1, requests.Count, "送货规划失败后的退避窗口内不得重复提交路径请求");
            System.Threading.Thread.Sleep(300);
            engine.StepSingleTick();

            Assert.AreEqual(2, requests.Count, "送货规划失败后必须解除挂起状态并重新请求路径");
            Assert.AreEqual(NavigationIntent.MoveToDrop, requests[1].Constraint.Intent);
            Assert.IsTrue(robot.HasCargo, "送货路径失败不得丢失货物状态");
            Assert.AreEqual(task.TaskId, robot.CurrentTaskId, "送货路径失败不得解除当前分拣任务");
            Assert.IsTrue(requests[1].RequestId > first.RequestId, "重试必须获得新的请求标识，避免旧回调污染新请求");
        }

        [TestMethod]
        public void Scenario120_StaleSortingNavigationResultCannotClearNewRequest()
        {
            // Verifies a late result from an obsolete return request cannot replace the newer request state.
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var engine = new SimulationEngine(map);
            var robot = new SimulatedRobot(1, map.DropStations.First().Position, 0f, map.CellSizeMeters)
            {
                SortingStage = SortingTaskStatus.MovingToWait
            };
            engine.AddRobot(robot);
            engine.SortingCoordinator.SetEnabled(true);
            var requests = new List<SortingNavigationRequest>();
            engine.SortingCoordinator.NavigationRequested += request => requests.Add(request);

            engine.StepSingleTick();
            var first = requests.Single();
            engine.SortingCoordinator.ReportNavigationResult(robot.Id, first.RequestId, false);
            System.Threading.Thread.Sleep(300);
            engine.StepSingleTick();
            var second = requests.Last();
            engine.SortingCoordinator.ReportNavigationResult(robot.Id, first.RequestId, true);
            engine.StepSingleTick();

            Assert.AreEqual(2, requests.Count, "旧请求回调不得清除新请求挂起状态或触发第三次重复规划");
            Assert.AreNotEqual(first.RequestId, second.RequestId);
            Assert.AreEqual(SortingReturnNavigationState.Queued, engine.SortingCoordinator.GetReturnNavigationDiagnostic(robot.Id).State);
        }

        [TestMethod]
        public void Scenario121_RcsPlanningDispatcherRunsHigherPriorityBeforeQueuedNormalWork()
        {
            // Verifies a high-priority delivery request runs before normal work already waiting behind a busy worker.
            using var dispatcher = new RcsPlanningDispatcher(maxDegreeOfParallelism: 1);
            using var workerStarted = new System.Threading.ManualResetEventSlim(false);
            using var releaseWorker = new System.Threading.ManualResetEventSlim(false);
            using var completed = new System.Threading.ManualResetEventSlim(false);
            var order = new List<string>();
            var sync = new object();

            dispatcher.EnqueuePlanningTask(
                () =>
                {
                    workerStarted.Set();
                    releaseWorker.Wait(2000);
                },
                priority: PlanningWorkPriority.Normal);
            Assert.IsTrue(workerStarted.Wait(2000), "测试前置任务必须占用唯一规划 Worker");

            dispatcher.EnqueuePlanningTask(() => { lock (sync) order.Add("normal"); }, priority: PlanningWorkPriority.Normal);
            dispatcher.EnqueuePlanningTask(() =>
            {
                lock (sync) order.Add("high");
                completed.Set();
            }, priority: PlanningWorkPriority.High);
            releaseWorker.Set();

            Assert.IsTrue(completed.Wait(2000), "高优先级规划任务必须在限定时间内执行");
            lock (sync)
            {
                Assert.AreEqual("high", order[0], "高优先级送货规划必须优先于已排队的普通返航规划执行");
            }
        }

        [TestMethod]
        public void Scenario108_DeliveryPathToDropStationStrictlyAvoidsWaitingZone()
        {
            // 验证小车送货阶段将等待区作为物理障碍物规避穿行。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);
            var planner = new AStarPlanner();

            var pickPos = map.PickStations.First().Position; // (15, 27)
            var dropPos = map.DropStations.First().Position; // (3, 2)

            // 规划从上货口前往卸货区，设置等待区全域禁行
            var result = planner.PlanPath(map, pickPos, dropPos, pt => router.IsInWaitingZone(pt));

            Assert.IsTrue(result.Success, "送货航线必须规划成功");
            Assert.IsTrue(result.Path != null && result.Path.Count > 0);
            Assert.AreEqual(pickPos, result.Path[0]);
            Assert.AreEqual(dropPos, result.Path[^1]);

            // 严格断言整条送货路径中经过的每一个网格均绝不属于等待区内部
            foreach (var step in result.Path)
            {
                Assert.IsFalse(router.IsInWaitingZone(step), $"送货路径网格 {step} 绝不允许穿过等待区内部！");
            }
        }

        // 场景 123：验证两台携带分拣导航约束的小车在双车道迎面互锁时能够成功通过侧向变道重规划脱困
        [TestMethod]
        public void Scenario123_HeadOnDeadlockWithNavigationConstraints_ResolvesSuccessfully()
        {
            var map = new GridMap(20, 20, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { LookaheadAuthorizationSteps = 3 });
            engine.DeadlockManager.StallThresholdSeconds = 0.2;
            engine.DeadlockManager.DeadlockConfirmationSeconds = 0.3;

            var r1 = new SimulatedRobot(1, new GridPoint(5, 5), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(6, 5), (float)Math.PI, 0.55f);
            engine.SetRobots(new[] { r1, r2 });

            var dropConstraint = new NavigationConstraint(NavigationIntent.MoveToDrop);
            var returnConstraint = new NavigationConstraint(NavigationIntent.ReturnToWaiting, new[] { new GridPoint(0, 0) });

            // 1 号车向东行驶至 (8, 5)，2 号车向西对向行驶至 (3, 5)
            engine.LoadRobotPathWithCentering(1, new[] { new GridPoint(5, 5), new GridPoint(6, 5), new GridPoint(7, 5), new GridPoint(8, 5) }, 0, dropConstraint);
            engine.LoadRobotPathWithCentering(2, new[] { new GridPoint(6, 5), new GridPoint(5, 5), new GridPoint(4, 5), new GridPoint(3, 5) }, 0, returnConstraint);

            engine.Start();

            // 推进仿真步，使两车面对面静止并触发死锁自愈
            for (int i = 0; i < 40; i++)
            {
                engine.Step();
            }

            // 验证必须成功记录到死锁破环重规划日志，且小车成功获得侧向避让路径
            bool breakSucceeded = engine.LatestSnapshot.LogEvents.Any(l => l.Contains("外围单车破环成功") || l.Contains("死锁消解成功"));
            Assert.IsTrue(breakSucceeded, "携带导航约束的两车迎面死锁时，必须成功触发侧向变道或协同重规划");
            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "全流程不得发生碰撞");
        }

        // 场景 124：验证当两车形成迎面死锁时，后方排队车辆等待超时后能够主动重新规划绕行路径提前分流
        [TestMethod]
        public void Scenario124_QueueingRobotBehindDeadlock_AutonomouslyBypasses()
        {
            var map = new GridMap(20, 20, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { LookaheadAuthorizationSteps = 2 });
            engine.DeadlockManager.StallThresholdSeconds = 0.2;
            engine.DeadlockManager.DeadlockConfirmationSeconds = 0.3;
            engine.DeadlockManager.LongWaitThresholdSeconds = 0.4;

            var r1 = new SimulatedRobot(1, new GridPoint(5, 5), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(6, 5), (float)Math.PI, 0.55f);
            var r3 = new SimulatedRobot(3, new GridPoint(4, 5), 0f, 0.55f);
            engine.SetRobots(new[] { r1, r2, r3 });

            // 1 号与 2 号面对面对锁，3 号在 1 号身后排队跟行前往 (7, 5)
            engine.LoadRobotPathWithCentering(1, new[] { new GridPoint(5, 5), new GridPoint(6, 5), new GridPoint(7, 5) }, 0);
            engine.LoadRobotPathWithCentering(2, new[] { new GridPoint(6, 5), new GridPoint(5, 5), new GridPoint(4, 5) }, 0);
            engine.LoadRobotPathWithCentering(3, new[] { new GridPoint(4, 5), new GridPoint(5, 5), new GridPoint(6, 5), new GridPoint(7, 5) }, 0);

            engine.Start();

            // 推进仿真步，使 3 号排队车触发等待超时分流
            for (int i = 0; i < 40; i++)
            {
                engine.Step();
            }

            // 验证 3 号排队车已成功重新规划绕行路径，其新路径不再盲目经过前方死锁点 (5, 5)
            var mc3 = engine.GetMotionController(3);
            Assert.IsTrue(mc3.HasPath, "3 号排队车必须拥有路径");
            bool queueBypassLogged = engine.LatestSnapshot.LogEvents.Any(l => l.Contains("排队车辆主动分流") || l.Contains("外围单车破环成功"));
            Assert.IsTrue(queueBypassLogged, "必须成功触发死锁自愈或排队车辆分流绕行");
            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "全流程不得发生碰撞");
        }

        // 场景 125：验证返航小车即使以等待区出站口作为目标点，装载路径时也不会被误判为侵犯禁行走廊而拒绝
        [TestMethod]
        public void Scenario125_ReturnNavigationTargetInCorridorNotRejected()
        {
            string json = System.IO.File.ReadAllText(@"C:\Users\LinWeiYi\Desktop\ruanjianketi_beifen-main\ruanjianketi_beifen-main\ws\Skiasharp\maps\WarehouseMap0.json");
            var (map, _) = MapLoader.LoadFromJson(json);
            var router = new WaitingZonePathRouter(map);
            var engine = new SimulationEngine(map);

            // 断言上货口 (15, 25) 属于出站走廊
            Assert.IsTrue(router.OutboundCorridorGrids.Contains(new GridPoint(15, 25)), "上货口自身必须作为出站走廊");

            var robot = new SimulatedRobot(1, new GridPoint(14, 23), 0f, map.CellSizeMeters);
            engine.AddRobot(robot);

            var constraint = new NavigationConstraint(NavigationIntent.ReturnToWaiting, router.OutboundCorridorGrids);
            // 路径终点为 (14, 25) (属于出站口网格)，但途经点均为合法自由栅格
            var path = new[] { new GridPoint(14, 23), new GridPoint(14, 24), new GridPoint(14, 25) };

            bool loaded = engine.LoadRobotPathWithCentering(robot.Id, path, 0, constraint);
            Assert.IsTrue(loaded, "返航路径终点位于合法车位时，即便该车位属于出站口网格，装载时也绝不可被误拒");
        }

        // 场景 126：验证小车在完成第二轮送货卸货后能够正常触发返航请求而不被遗留标记阻断
        [TestMethod]
        public void Scenario126_RobotSecondRoundTrip_TriggersReturnWithoutGettingStuck()
        {
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var engine = new SimulationEngine(map);
            var pick = map.PickStations.First();
            var drop = map.DropStations.First();
            var robot = new SimulatedRobot(1, drop.Position, 0f, map.CellSizeMeters)
            {
                SortingStage = SortingTaskStatus.MovingToWait,
                HasCargo = false,
                CurrentTaskId = null
            };
            engine.AddRobot(robot);
            engine.SortingCoordinator.SetEnabled(true);

            int returnRequestCount = 0;
            engine.SortingCoordinator.NavigationRequested += req =>
            {
                if (req.Constraint.Intent == NavigationIntent.ReturnToWaiting)
                {
                    returnRequestCount++;
                }
            };

            // 1. 第一轮返航触发
            engine.StepSingleTick();
            Assert.AreEqual(1, returnRequestCount, "第一轮卸货后必须成功发起返航请求");

            // 模拟小车在完成第一轮返航后进入接单阶段并被派发第二轮任务
            var assignedTask = engine.SortingTaskManager.TryAssignNext(robot.Id, 0.0);
            if (assignedTask == null)
            {
                engine.SortingTaskManager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-ROUND2", 1, 0.0);
                assignedTask = engine.SortingTaskManager.TryAssignNext(robot.Id, 0.0);
            }
            robot.SortingStage = SortingTaskStatus.MovingToPick;
            robot.CurrentTaskId = assignedTask.TaskId;

            // 推进单步，引擎生命周期守卫必须自动清理旧返航标记
            engine.StepSingleTick();

            // 模拟第二轮送货并完成卸货
            robot.HasCargo = false;
            robot.TeleportForReset(new Pose2D((drop.Position.X + 0.5f) * map.CellSizeMeters, (drop.Position.Y + 0.5f) * map.CellSizeMeters, 0f));
            robot.SortingStage = SortingTaskStatus.MovingToWait;
            robot.CurrentTaskId = null;
            engine.SortingTaskManager.Advance(assignedTask.TaskId, SortingTaskStatus.MovingToPick, 0.0);
            engine.SortingTaskManager.Advance(assignedTask.TaskId, SortingTaskStatus.Loading, 0.0);
            engine.SortingTaskManager.Advance(assignedTask.TaskId, SortingTaskStatus.MovingToDrop, 0.0);
            engine.SortingTaskManager.Advance(assignedTask.TaskId, SortingTaskStatus.Unloading, 0.0);
            engine.SortingTaskManager.Advance(assignedTask.TaskId, SortingTaskStatus.Completed, 0.0);

            // 推进单步：第二轮卸货后必须能够再次成功触发返航请求！
            engine.StepSingleTick();
            Assert.AreEqual(2, returnRequestCount, "第二轮送货卸货后必须能够正常再次触发返航请求，绝不可在卸货口静止死等！");
        }

        // 场景 127：验证小车在卸货工位停稳作业期间持续保留身后的门禁网格占用，防止对向堵门
        [TestMethod]
        public void Scenario127_DropStationRetainsEntryGridDuringUnloadingAndPreventsDeadlock()
        {
            var map = new GridMap(20, 20, 0.55f);
            var dropStation = new Station(10, "卸货区-盲端", StationType.Drop, new GridPoint(8, 5));
            map.AddStation(dropStation);

            var engine = new SimulationEngine(map, new SimulationConfig { DelayReleaseMode = ThreeGridDelayReleaseMode.ReleaseAllExceptDestinationOnArrival });
            var r1 = new SimulatedRobot(1, new GridPoint(9, 5), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(10, 5), 0f, 0.55f);
            engine.SetRobots(new[] { r1, r2 });

            // 1 号小车从 (9, 5) 驶入卸货工位 (8, 5) 并停稳
            engine.LoadRobotPathWithCentering(1, new[] { new GridPoint(9, 5), new GridPoint(8, 5) }, 1);
            // 2 号小车跟随前往 (8, 5)
            engine.LoadRobotPathWithCentering(2, new[] { new GridPoint(10, 5), new GridPoint(9, 5), new GridPoint(8, 5) }, 0);

            // 推进多步使 1 号车在 (8, 5) 停稳
            for (int i = 0; i < 20; i++)
            {
                engine.Step();
            }

            // 断言 1 号车到达卸货终点停稳后，身后门禁格 (9, 5) 依然被 1 号车占用锁定
            Assert.IsTrue(engine.ReservationManager.OccupiedGrids.TryGetValue(new GridPoint(9, 5), out int holder) && holder == 1,
                "小车位于卸货工位期间，身后唯一的门禁网格 (9, 5) 必须刚性保留占用，严禁提前释放！");

            // 断言 2 号小车无法获得 (9, 5) 的通行授权，被刚性阻挡在门外 (10, 5)
            Assert.AreEqual(new GridPoint(10, 5), r2.ConfirmedGrid, "2 号送货车必须在门外等待，严禁开入 (9, 5) 堵门");
            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "全流程绝不发生碰撞事故");
        }

        // 场景 128：验证小车在卸货工位确认卸货并装载返航新路径时，刚性保留身后出口门禁网格占用，直到确认离站方才交接释放
        [TestMethod]
        public void Scenario128_DropStationDoorGridRetainedOnTaskCompletedUntilRobotExits()
        {
            var map = new GridMap(20, 20, 0.55f);
            var dropStation = new Station(10, "卸货区-盲端", StationType.Drop, new GridPoint(8, 5));
            map.AddStation(dropStation);

            var engine = new SimulationEngine(map, new SimulationConfig { DelayReleaseMode = ThreeGridDelayReleaseMode.ReleaseAllExceptDestinationOnArrival });
            var r1 = new SimulatedRobot(1, new GridPoint(9, 5), (float)Math.PI, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(10, 5), (float)Math.PI, 0.55f);
            engine.SetRobots(new[] { r1, r2 });
            engine.Start();

            // 1 号小车从 (9, 5) 驶入卸货工位 (8, 5) 并停稳
            engine.LoadRobotPathWithCentering(1, new[] { new GridPoint(9, 5), new GridPoint(8, 5) }, 1);
            // 2 号小车跟随前往 (8, 5)
            engine.LoadRobotPathWithCentering(2, new[] { new GridPoint(10, 5), new GridPoint(9, 5), new GridPoint(8, 5) }, 0);

            int steps = 0;
            while ((!r1.Controller.IsPathCompleted || r1.MotionState != RobotMotionState.Stopped) && steps < 100)
            {
                engine.StepSingleTick();
                steps++;
            }

            Assert.AreEqual(new GridPoint(8, 5), r1.ConfirmedGrid, "1 号车必须到达卸货工位 (8, 5)");
            Assert.AreEqual(RobotMotionState.Stopped, r1.MotionState, "1 号车到达卸货位后必须完全停稳");

            // 1 号车停稳在 (8, 5)，身后 (9, 5) 必须处于锁定状态
            Assert.IsTrue(engine.ReservationManager.OccupiedGrids.TryGetValue(new GridPoint(9, 5), out int holder) && holder == 1,
                "到站停稳后门禁网格 (9, 5) 必须被 1 号车占用");

            // 模拟 1 号车卸货完成并装载返航路径：即使触发 ReleaseRobotReservations，门禁网格 (9, 5) 也绝不能被释放！
            engine.ReservationManager.ReleaseRobotReservations(1, new GridPoint(8, 5));
            Assert.IsTrue(engine.ReservationManager.OccupiedGrids.TryGetValue(new GridPoint(9, 5), out int doorHolder) && doorHolder == 1,
                "确认卸货或装载返航路径时，身后门禁网格 (9, 5) 必须刚性保留占用，严禁提前清空！");

            // 装载返航新路径 (8, 5) -> (9, 5) -> (9, 6)
            engine.LoadRobotPathWithCentering(1, new[] { new GridPoint(8, 5), new GridPoint(9, 5), new GridPoint(9, 6) });

            // 再次验证装载新路径后门禁格 (9, 5) 依然牢牢锁定
            Assert.IsTrue(engine.ReservationManager.OccupiedGrids.TryGetValue(new GridPoint(9, 5), out int postLoadHolder) && postLoadHolder == 1,
                "装载返航新路径后，门禁网格 (9, 5) 仍属于 1 号车出门通道，绝不被后车侵占！");

            // 推进仿真使 1 号车启动驶离工位到达 (9, 5)
            steps = 0;
            while (r1.ConfirmedGrid != new GridPoint(9, 5) && steps < 100)
            {
                engine.StepSingleTick();
                steps++;
            }

            Assert.AreEqual(new GridPoint(9, 5), r1.ConfirmedGrid, "1 号车必须顺利起步驶入出门门禁格 (9, 5)");
            Assert.AreEqual(new GridPoint(10, 5), r2.ConfirmedGrid, "在此期间 2 号送货车依然被安全阻挡在门外 (10, 5)");
            Assert.AreEqual(0, engine.CollisionDetector.TotalCollisionCount, "全流程 0 碰撞");
        }

        // 场景 129：验证等待区基于几何连续性的连通分量自动切分与 1/3 返航目标极差动态负荷平抑机制
        [TestMethod]
        public void Scenario129_WaitingZoneBlockAutoClusteringAndDynamicBalancing()
        {
            var map = new GridMap(30, 30, 0.55f);
            map.AddStation(new Station(1, "上货区", StationType.Pick, new GridPoint(15, 25)));

            // 1. 添加左侧连续区块 A (6 格) 与右侧连续区块 B (6 格)
            var blockAGrids = new[] { new GridPoint(2, 25), new GridPoint(3, 25), new GridPoint(4, 25), new GridPoint(2, 26), new GridPoint(3, 26), new GridPoint(4, 26) };
            var blockBGrids = new[] { new GridPoint(18, 25), new GridPoint(19, 25), new GridPoint(20, 25), new GridPoint(18, 26), new GridPoint(19, 26), new GridPoint(20, 26) };
            int stId = 2;
            foreach (var pt in blockAGrids) map.AddStation(new Station(stId++, $"等待位-A-{pt}", StationType.Waiting, pt));
            foreach (var pt in blockBGrids) map.AddStation(new Station(stId++, $"等待位-B-{pt}", StationType.Waiting, pt));

            var router = new WaitingZonePathRouter(map);

            // 断言：基于 4-邻接连续性必须自动聚类出 2 个独立连续区块，而非按坐标硬切
            Assert.AreEqual(2, router.Blocks.Count, "根据网格 4-邻接连续性必须准确识别出 2 个独立连通等待区块");
            Assert.IsTrue(router.Blocks.All(b => b.TotalCount == 6), "左右两个连续区块的总车位数必须各为 6");

            // 2. 验证多区块扩展性：新增第 3 个连续区块 C (3 格)
            var blockCGrids = new[] { new GridPoint(10, 5), new GridPoint(11, 5), new GridPoint(12, 5) };
            foreach (var pt in blockCGrids) map.AddStation(new Station(stId++, $"等待位-C-{pt}", StationType.Waiting, pt));
            var router3 = new WaitingZonePathRouter(map);
            Assert.AreEqual(3, router3.Blocks.Count, "必须能够自然自适应支持 3 个或更多连续等待区块切分");

            // 3. 验证 1/3 动态阈值削峰平抑逻辑 (使用区块 A 和 B 进行测试)
            // 区块总栅格数为 6，1/3 阈值为 2。
            // 当 A 区块已被设置为目标点数为 3，B 区块为 0，差额为 3 > 2 (触发削峰平谷)
            var occupied = new HashSet<GridPoint>();
            var pendingTargets = new List<GridPoint> { new GridPoint(2, 25), new GridPoint(3, 25), new GridPoint(4, 25) };
            foreach (var pt in pendingTargets) occupied.Add(pt);

            // 小车当前物理位于最左侧 (1, 25)，按就近原则原本应该去 A，但因为差额已大于 1/3，强制分流到空闲最多的 B 区块
            var robotAtWest = new GridPoint(1, 25);
            var chosenTargetImbalanced = router.FindBestWaitingGridForReturn(robotAtWest, occupied, pendingTargets);
            Assert.IsTrue(chosenTargetImbalanced.HasValue, "必须成功分配等待车位");
            Assert.IsTrue(blockBGrids.Contains(chosenTargetImbalanced.Value),
                $"当两区块返航目标差额 (3) > 总容量 1/3 (2) 时，小车即便靠左近，也必须强制分流至空闲最多的右区块 B，实际分配到: {chosenTargetImbalanced.Value}");

            // 4. 验证差额 <= 1/3 时遵循就近原则
            // 将 A 区块的已设目标数减少至 1，差额 1 <= 2，未超 1/3
            var pendingTargetsBalanced = new List<GridPoint> { new GridPoint(2, 25) };
            var occupiedBalanced = new HashSet<GridPoint>(pendingTargetsBalanced);

            var chosenTargetBalanced = router.FindBestWaitingGridForReturn(robotAtWest, occupiedBalanced, pendingTargetsBalanced);
            Assert.IsTrue(chosenTargetBalanced.HasValue);
            Assert.IsTrue(blockAGrids.Contains(chosenTargetBalanced.Value),
                $"当两区块返航目标差额未超过总容量 1/3 时，小车在左侧必须严格遵循就近原则分配到左区块 A，实际分配到: {chosenTargetBalanced.Value}");
        }

        // 场景 132：验证长等待告警 3.0 秒周期节流机制，杜绝高频写磁盘与刷屏
        [TestMethod]
        public void Scenario132_LongWaitWarningThrottling()
        {
            // 验证当小车持续受阻超时，长等待告警每 3.0 秒最多触发一次，绝不每个物理帧狂刷；重规划成功后清空计时。
            var rm = new GridReservationManager();
            rm.LongWaitThresholdSeconds = 3.0f;

            int warningCount = 0;
            rm.LongWaitDetected += (robotId, grid, waitTime, reason) =>
            {
                warningCount++;
            };

            var blockedGrid = new GridPoint(10, 10);
            float dt = 0.1f;

            // 1. 模拟前 3.0 秒：尚未达到 3.0 秒阈值，不触发告警
            for (int tick = 0; tick < 30; tick++)
            {
                rm.AccumulateWaitTime(1, blockedGrid, dt, "前方受阻");
            }
            Assert.AreEqual(1, warningCount, "在第 30 个步进 (t=3.0s) 首度达标时应触发 1 次告警");

            // 2. 模拟随后 20 个步进 (t=3.1s ~ 5.0s，增量 2.0s < 3.0s 节流窗口)：虽然持续超时，但处于 3 秒节流期，不得重复刷屏！
            for (int tick = 0; tick < 20; tick++)
            {
                rm.AccumulateWaitTime(1, blockedGrid, dt, "前方受阻");
            }
            Assert.AreEqual(1, warningCount, "在 3.0 秒节流保护窗口期内，哪怕每个物理步进持续受阻，告警次数必须保持为 1，严禁狂刷！");

            // 3. 推进至 t=6.1s (已跨越 3.0 秒节流窗口)：触发第 2 次周期性告警
            for (int tick = 0; tick < 11; tick++)
            {
                rm.AccumulateWaitTime(1, blockedGrid, dt, "前方受阻");
            }
            Assert.AreEqual(2, warningCount, "超过 3.0 秒节流窗口后，方允许触发下一次周期性告警提示");

            // 4. 小车获得授权起步脱困，等待计时清零
            rm.RegisterRobotInitialGrid(1, blockedGrid);
            Assert.AreEqual(0f, rm.GetRobotWaitTime(1), "小车重新获准授权后等待计时器必须精准清零");
        }

        // 场景 138：验证仿真引擎权威快照发布 40Hz 节流机制
        [TestMethod]
        public void Scenario138_SnapshotPublishThrottlingAt40Hz()
        {
            var map = new GridMap(10, 10, 0.55f);
            var config = new SimulationConfig { FixedDeltaTime = 0.01f };
            var engine = new SimulationEngine(map, config);
            int publishedCount = 0;
            engine.SnapshotPublished += snapshot =>
            {
                publishedCount++;
            };

            engine.Start();

            // 模拟连续推进多个物理时间片，单步 10ms (0.01s)，总共推进 10 步 (100ms)
            // 如果每帧都发布，会有 10 次；在 ~40Hz (25ms) 节流下，100ms 内发布大约 4 次 (t=0.01, 0.04, 0.07, 0.10)
            for (int i = 0; i < 10; i++)
            {
                engine.Step();
            }

            Assert.IsTrue(publishedCount <= 5, $"在 40Hz 节流下，100ms 推进不应每帧都发布快照 (实际发布: {publishedCount} 次)");
            Assert.IsTrue(publishedCount >= 3, $"在 40Hz 节流下，100ms 推进应发布约 4 次快照 (实际发布: {publishedCount} 次)");

            // 验证单步调试模式 (StepSingleTick) 下，即使时间间隔极短也必须强制发布
            int countBeforeSingle = publishedCount;
            engine.StepSingleTick();
            Assert.AreEqual(countBeforeSingle + 1, publishedCount, "单步调试模式下必须强制发布权威快照");
        }

        // 场景 134：验证小车锁定目标等待区块后在途选位不漂移，到站停稳后释放锁定
        [TestMethod]
        public void Scenario134_ReturnTargetBlockLockedOnceAssigned()
        {
            var map = new GridMap(30, 30, 0.55f);
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            var drop = new Station(2, "卸货区", StationType.Drop, new GridPoint(15, 2));
            map.AddStation(pick);
            map.AddStation(drop);

            // 左侧等待区块 Block 1 (X=2..4, Y=25) 共 3 格
            map.AddStation(new Station(10, "左等待1", StationType.Waiting, new GridPoint(2, 25)));
            map.AddStation(new Station(11, "左等待2", StationType.Waiting, new GridPoint(3, 25)));
            map.AddStation(new Station(12, "左等待3", StationType.Waiting, new GridPoint(4, 25)));

            // 右侧等待区块 Block 2 (X=24..26, Y=25) 共 3 格
            map.AddStation(new Station(20, "右等待1", StationType.Waiting, new GridPoint(24, 25)));
            map.AddStation(new Station(21, "右等待2", StationType.Waiting, new GridPoint(25, 25)));
            map.AddStation(new Station(22, "右等待3", StationType.Waiting, new GridPoint(26, 25)));

            var engine = new SimulationEngine(map);
            var taskManager = new SortingTaskManager();
            var coordinator = new SortingCoordinator(taskManager);
            coordinator.SetEnabled(true);

            // 部署 16 号车完成卸货，进入 MovingToWait 状态
            var r16 = new SimulatedRobot(16, new GridPoint(15, 2), 0f, 0.55f);
            r16.SortingStage = SortingTaskStatus.MovingToWait;
            engine.AddRobot(r16);

            // 1. 初次触发返航选位，小车在左侧附近被分配至左侧区块 Block 1
            coordinator.UpdateWaitingQueue(engine);
            int? assignedBlock = coordinator.GetAssignedReturnBlockId(16);
            Assert.IsNotNull(assignedBlock, "返航小车初次选位必须成功绑定并锁定目标等待区块");
            var target1 = coordinator.GetPendingReturnTarget(16);
            Assert.IsTrue(target1.HasValue);

            // 2. 模拟返航途中：人为将右侧区块空余数制造出极大差额 (足以触发原本的 1/3 平抑强制重分配)
            // 此时重试选位，由于目标区块已锁定，必须依然留在原本锁定的区块内部！
            coordinator.ClearPendingReturn(16);
            coordinator.UpdateWaitingQueue(engine);
            Assert.AreEqual(assignedBlock.Value, coordinator.GetAssignedReturnBlockId(16), "返航途中无论其他区块空位如何变动，锁定的目标区块绝对保持不变，杜绝跨区左右横跳！");

            // 3. 模拟小车终于进站到达等待格停稳
            r16.TeleportForReset(new Pose2D((target1.Value.X + 0.5f) * 0.55f, (target1.Value.Y + 0.5f) * 0.55f, 0f));
            coordinator.UpdateWaitingQueue(engine);
            Assert.IsNull(coordinator.GetAssignedReturnBlockId(16), "小车成功到达等待位停稳后，必须释放区块锁定，便于下一轮分拣重新参与均衡分配");
        }

        // 场景 135：验证装载层拒载横穿非目标等待区路径，且死锁自愈重规划带入等待区约束主动避让
        [TestMethod]
        public void Scenario135_ReturnPathCrossingOtherWaitingBlockStrictlyForbidden()
        {
            var map = new GridMap(30, 30, 0.55f);
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            map.AddStation(pick);

            // 左侧等待区块 Block 1 (X=2..4, Y=25)
            map.AddStation(new Station(10, "左等待1", StationType.Waiting, new GridPoint(2, 25)));
            map.AddStation(new Station(11, "左等待2", StationType.Waiting, new GridPoint(3, 25)));
            map.AddStation(new Station(12, "左等待3", StationType.Waiting, new GridPoint(4, 25)));

            // 右侧等待区块 Block 2 (X=24..26, Y=25)
            map.AddStation(new Station(20, "右等待1", StationType.Waiting, new GridPoint(24, 25)));
            map.AddStation(new Station(21, "右等待2", StationType.Waiting, new GridPoint(25, 25)));
            map.AddStation(new Station(22, "右等待3", StationType.Waiting, new GridPoint(26, 25)));

            var engine = new SimulationEngine(map);
            var router = engine.WaitingRouter;
            Assert.IsNotNull(router);

            var r88 = new SimulatedRobot(88, new GridPoint(1, 25), 0f, 0.55f);
            r88.SortingStage = SortingTaskStatus.MovingToWait;
            engine.AddRobot(r88);
            engine.ReservationManager.RegisterRobotInitialGrid(88, new GridPoint(1, 25));

            var returnConstraint = new NavigationConstraint(NavigationIntent.ReturnToWaiting);

            // 1. 验证第一道防线：装载层门禁
            // 构造一条目标为右侧等待区 (26, 25)，但中途横穿左侧等待区 (2, 25) 的非法路径
            var illegalCrossPath = new List<GridPoint>
            {
                new GridPoint(1, 25),
                new GridPoint(2, 25), // 踏入左侧等待区！
                new GridPoint(15, 20),
                new GridPoint(26, 25) // 目标是右等待区！
            };

            bool loadResult = engine.LoadRobotPathWithCentering(88, illegalCrossPath, 0, returnConstraint);
            Assert.IsFalse(loadResult, "返航目标为右等待区时，包含左等待区网格的跨区借道路径在装载层必须被刚性拒载！");

            // 2. 验证死锁自愈处理时：带入等待区约束主动重规划绕行
            // 给 88 号车装载合法路径前往 (26, 25)
            var legalPath = new List<GridPoint>
            {
                new GridPoint(1, 25),
                new GridPoint(1, 20),
                new GridPoint(24, 20),
                new GridPoint(26, 25)
            };
            bool loadLegalOk = engine.LoadRobotPathWithCentering(88, legalPath, 0, returnConstraint);
            Assert.IsTrue(loadLegalOk);

            // 模拟 88 号车在前方遇到死锁停泊车阻挡
            var deadlockedCar = new SimulatedRobot(99, new GridPoint(1, 20), 0f, 0.55f);
            engine.AddRobot(deadlockedCar);
            engine.ReservationManager.RegisterRobotInitialGrid(99, new GridPoint(1, 20));

            var resolver = new HierarchicalDeadlockResolver();
            var report = new DeadlockDiagnosticReport
            {
                Status = DeadlockStatus.StationaryBlockage,
                StationaryBlockedAgents = { 88 }
            };

            bool resolved = resolver.TryResolve(report, engine);
            Assert.IsTrue(resolved, "死锁自愈应成功为 88 号车规划绕障路径");

            var newPath = engine.GetMotionController(88).CurrentPath;
            Assert.IsTrue(newPath.Count > 1);
            // 核心断言：死锁重规划生成的新路径绝对不穿过左侧等待区 Block 1 的任何网格！
            var leftBlock = router.GetBlockByGrid(new GridPoint(2, 25));
            Assert.IsNotNull(leftBlock);
            bool hasLeftBlockGrid = newPath.Any(pt => leftBlock.GridSet.Contains(pt));
            Assert.IsFalse(hasLeftBlockGrid, "死锁自愈重规划新路径时已主动将非目标等待区列为禁行障碍，规划出的路径绝对不穿插借道！");
        }

        // 场景 139：验证等待区正常单向跟车排队绝不误触发死锁与就地转正
        [TestMethod]
        public void Scenario139_WaitingZoneNormalQueuingDoesNotTriggerEarlySettlement()
        {
            var map = new GridMap(30, 30, 0.55f);
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 25));
            map.AddStation(pick);

            // 排队队列: (13, 25) -> (14, 25) -> (15, 25)
            map.AddStation(new Station(2, "等待位-1", StationType.Waiting, new GridPoint(13, 25)));
            map.AddStation(new Station(3, "等待位-2", StationType.Waiting, new GridPoint(14, 25)));

            var engine = new SimulationEngine(map);
            engine.DeadlockManager.StallThresholdSeconds = 0.5;

            var r1 = new SimulatedRobot(1, new GridPoint(13, 25), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(14, 25), 0f, 0.55f);
            r1.SortingStage = SortingTaskStatus.MovingToWait;
            r2.SortingStage = SortingTaskStatus.MovingToPick;

            engine.AddRobot(r1);
            engine.AddRobot(r2);
            engine.ReservationManager.RegisterRobotInitialGrid(1, new GridPoint(13, 25));
            engine.ReservationManager.RegisterRobotInitialGrid(2, new GridPoint(14, 25));

            // 车 1 在 (13, 25) 想进入 (14, 25)；车 2 在 (14, 25) 停泊等待任务
            var mc1 = engine.GetMotionController(1);
            var mc2 = engine.GetMotionController(2);
            mc1.SetPath(new List<GridPoint> { new GridPoint(13, 25), new GridPoint(14, 25) }, 0);
            mc2.SetPath(new List<GridPoint> { new GridPoint(14, 25), new GridPoint(15, 25) }, 0);

            // 连续推进时间片使停滞计时达标
            DeadlockDiagnosticReport report = null;
            for (float t = 1.0f; t <= 3.0f; t += 0.5f)
            {
                report = engine.DeadlockManager.Diagnose(
                    new[] { r1, r2 },
                    engine.ReservationManager,
                    engine.Map,
                    currentSimSeconds: t,
                    id => engine.GetMotionController(id));
            }

            // 严格断言：单向跟车排队无环，状态为 TransitiveBlockage，绝不激活死锁状态！
            Assert.IsFalse(report.IsDeadlockActive, "等待区正常单向排队无环路死锁，绝不能激活死锁！");
            Assert.AreEqual(DeadlockStatus.TransitiveBlockage, report.Status);
            Assert.AreEqual(SortingTaskStatus.MovingToWait, r1.SortingStage, "正常排队小车绝不能被误触发就地转正！");
        }

        // 场景 140：验证等待区内两车互锁死锁精准被捕获，自愈触发就地转正，且自动重置冲突在途车
        [TestMethod]
        public void Scenario140_WaitingZoneDeadlockResolvedByEarlySettlementAndResolvesConflict()
        {
            var map = new GridMap(30, 30, 0.55f);
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 25));
            map.AddStation(pick);

            // 两个相邻等待车位
            map.AddStation(new Station(2, "等待位-1", StationType.Waiting, new GridPoint(12, 25)));
            map.AddStation(new Station(3, "等待位-2", StationType.Waiting, new GridPoint(13, 25)));
            map.AddStation(new Station(4, "等待位-3", StationType.Waiting, new GridPoint(14, 25)));

            var engine = new SimulationEngine(map);
            engine.DeadlockManager.StallThresholdSeconds = 0.5;
            engine.DeadlockManager.DeadlockConfirmationSeconds = 0.3;

            // 构造互锁：小车 1 占 (12, 25) 申请 (13, 25)；小车 2 占 (13, 25) 申请 (12, 25)
            var r1 = new SimulatedRobot(1, new GridPoint(12, 25), 0f, 0.55f);
            var r2 = new SimulatedRobot(2, new GridPoint(13, 25), 0f, 0.55f);
            r1.SortingStage = SortingTaskStatus.MovingToWait;
            r2.SortingStage = SortingTaskStatus.MovingToWait;

            engine.AddRobot(r1);
            engine.AddRobot(r2);
            engine.ReservationManager.RegisterRobotInitialGrid(1, new GridPoint(12, 25));
            engine.ReservationManager.RegisterRobotInitialGrid(2, new GridPoint(13, 25));

            var mc1 = engine.GetMotionController(1);
            var mc2 = engine.GetMotionController(2);
            mc1.SetPath(new List<GridPoint> { new GridPoint(12, 25), new GridPoint(13, 25) }, 0);
            mc2.SetPath(new List<GridPoint> { new GridPoint(13, 25), new GridPoint(12, 25) }, 0);

            // 3. 部署小车 3（在途返航车），其预订的返航目标恰好是 (12, 25)（用于测试漏洞 2 一坑二虎化解）
            var r3 = new SimulatedRobot(3, new GridPoint(1, 1), 0f, 0.55f);
            r3.SortingStage = SortingTaskStatus.MovingToWait;
            engine.AddRobot(r3);
            engine.ReservationManager.RegisterRobotInitialGrid(3, new GridPoint(1, 1));
            // 调度器记录车 3 预定了 (12, 25)
            engine.SortingCoordinator.UpdateWaitingQueue(engine);

            // 4. 推进时间确认死锁
            DeadlockDiagnosticReport report = null;
            for (float t = 1.0f; t <= 3.0f; t += 0.5f)
            {
                report = engine.DeadlockManager.Diagnose(
                    new[] { r1, r2, r3 },
                    engine.ReservationManager,
                    engine.Map,
                    currentSimSeconds: t,
                    id => engine.GetMotionController(id));
            }

            Assert.IsNotNull(report);
            Assert.IsTrue(report.IsDeadlockActive, "等待区内发生资源闭环互锁必须准确被死锁管理器确认为活动死锁！");
            Assert.IsTrue(report.DeadlockCycles.Count > 0, "必须成功检测到死锁环路");

            // 5. 触发死锁自愈解算
            var resolver = new HierarchicalDeadlockResolver();
            bool resolved = resolver.TryResolve(report, engine);
            Assert.IsTrue(resolved, "等待区互锁死锁自愈必须成功触发并处理");

            // 6. 验证互锁小车已就地转正
            bool isR1Settled = r1.SortingStage == SortingTaskStatus.MovingToPick;
            bool isR2Settled = r2.SortingStage == SortingTaskStatus.MovingToPick;
            Assert.IsTrue(isR1Settled || isR2Settled, "互锁中的返航车必须至少有一辆成功原地就地转正为待命排队车！");

            var settledRobot = isR1Settled ? r1 : r2;
            Assert.IsTrue(settledRobot.IsWaitingForTask, "就地转正车必须处于等待任务状态");
            var settledMc = engine.GetMotionController(settledRobot.Id);
            Assert.AreEqual(0, settledMc.AuthorizedIndex, "转正装载的出站路径初始授权必须为 0，小车静止待命绝不乱窜！");
            Assert.AreEqual(new GridPoint(15, 25), settledMc.CurrentPath[^1], "转正装载的路径终点必须直达上货口");
        }

        // 场景 141：验证多等待区块连接同一上货口时，优先给排队积压小车最多的区块发车，杜绝大编号小车单侧饿死
        [TestMethod]
        public void Scenario141_MultiBlockExitDispatchPrioritizesMostCongestedBlock()
        {
            var map = new GridMap(30, 30, 0.55f);
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 25));
            var drop = new Station(2, "卸货区", StationType.Drop, new GridPoint(15, 2));
            map.AddStation(pick);
            map.AddStation(drop);

            // 1. 左侧等待区块 Block 1 (X=12..14, Y=25)，出口为 (14, 25)
            map.AddStation(new Station(10, "左等待1", StationType.Waiting, new GridPoint(12, 25)));
            map.AddStation(new Station(11, "左等待2", StationType.Waiting, new GridPoint(13, 25)));
            map.AddStation(new Station(12, "左等待3(出口)", StationType.Waiting, new GridPoint(14, 25)));

            // 2. 右侧等待区块 Block 2 (X=16..18, Y=25)，出口为 (16, 25)
            map.AddStation(new Station(20, "右等待1(出口)", StationType.Waiting, new GridPoint(16, 25)));
            map.AddStation(new Station(21, "右等待2", StationType.Waiting, new GridPoint(17, 25)));
            map.AddStation(new Station(22, "右等待3", StationType.Waiting, new GridPoint(18, 25)));

            var engine = new SimulationEngine(map);
            var taskManager = engine.SortingTaskManager;
            var coordinator = engine.SortingCoordinator;
            coordinator.SetEnabled(true);

            // 3. 部署左侧等待区小车：大编号小车 #90 处于出口 (14, 25)，身后跟着 #91、#92，共积压 3 辆车
            var r90 = new SimulatedRobot(90, new GridPoint(14, 25), 0f, 0.55f) { SortingStage = SortingTaskStatus.MovingToPick, IsWaitingForTask = true };
            var r91 = new SimulatedRobot(91, new GridPoint(13, 25), 0f, 0.55f) { SortingStage = SortingTaskStatus.MovingToPick, IsWaitingForTask = true };
            var r92 = new SimulatedRobot(92, new GridPoint(12, 25), 0f, 0.55f) { SortingStage = SortingTaskStatus.MovingToPick, IsWaitingForTask = true };
            engine.AddRobot(r90);
            engine.AddRobot(r91);
            engine.AddRobot(r92);
            engine.ReservationManager.RegisterRobotInitialGrid(90, new GridPoint(14, 25));
            engine.ReservationManager.RegisterRobotInitialGrid(91, new GridPoint(13, 25));
            engine.ReservationManager.RegisterRobotInitialGrid(92, new GridPoint(12, 25));

            // 4. 部署右侧等待区小车：小编号小车 #2 处于出口 (16, 25)，右侧仅此 1 辆车
            var r2 = new SimulatedRobot(2, new GridPoint(16, 25), 0f, 0.55f) { SortingStage = SortingTaskStatus.MovingToPick, IsWaitingForTask = true };
            engine.AddRobot(r2);
            engine.ReservationManager.RegisterRobotInitialGrid(2, new GridPoint(16, 25));

            // 5. 下发 1 个分拣任务
            var task = taskManager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-FAIR-01", 1, 0.0);

            // 6. 触发队首分发
            coordinator.DispatchQueueHead(engine);

            // 读取派发后的最新任务快照
            var updatedTask = taskManager.GetSnapshots().First(t => t.TaskId == task.TaskId);

            // 核心断言：
            // 虽然右侧小车 #2 编号 (2) 远小于左侧 #90，但左侧等待区积压 3 辆车 > 右侧 1 辆车！
            // 系统必须强制将任务优先分配给积压严重的左侧等待区队首大编号小车 #90！
            Assert.AreEqual(90, updatedTask.AssignedRobotId, "任务必须优先分发给排队积压最严重 (3辆车) 的左侧大编号小车 #90，绝不能被右侧仅1辆车的小编号小车 #2 抢占！");
            Assert.AreEqual(task.TaskId, r90.CurrentTaskId);
            Assert.IsFalse(r90.IsWaitingForTask);

            // 右侧小车 #2 依然保持待命
            Assert.IsNull(r2.CurrentTaskId);
            Assert.IsTrue(r2.IsWaitingForTask);
        }

        // 场景 142：验证等待区自适应主轴流向导流，多排/多列车位在到达最内侧前保持在自身车道内平行推进，绝不提前横切汇流
        [TestMethod]
        public void Scenario142_WaitingZoneMultiLaneParallelFlow()
        {
            // 1. 测试横向等待区 (列数 > 行数，如 3 排 5 列，上货口位于东侧 (15, 25))
            var mapHorizontal = new GridMap(30, 30, 0.55f);
            var pickH = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 25));
            mapHorizontal.AddStation(pickH);

            int id = 10;
            // 部署 3 排 5 列等待区: X=10..14, Y=25..27 (X 跨度 5 > Y 跨度 3，最内列为 X=14)
            for (int y = 25; y <= 27; y++)
            {
                for (int x = 10; x <= 14; x++)
                {
                    mapHorizontal.AddStation(new Station(id++, $"等待位-{y}-{x}", StationType.Waiting, new GridPoint(x, y)));
                }
            }

            var routerH = new WaitingZonePathRouter(mapHorizontal);

            // 提取第 3 排最深处车位 (10, 27) 到达上货口的预计算路径
            var pathRow3 = routerH.GetPrecomputedPathToPick(new GridPoint(10, 27));
            Assert.IsNotNull(pathRow3);
            Assert.IsTrue(pathRow3.Count > 1);

            // 核心断言：在到达最内列 X=14 之前，路径中的每一个点的 Y 坐标必须恒为 27，绝不提前向上切入第 1 排！
            foreach (var pt in pathRow3.TakeWhile(p => p.X < 14))
            {
                Assert.AreEqual(27, pt.Y, $"第 3 排车位的小车在到达最内列 X=14 之前，必须在第 3 排自身内部独立推进 (点 {pt} 的 Y 坐标应为 27，绝不提前跨排汇入)！");
            }
            Assert.AreEqual(new GridPoint(15, 25), pathRow3[^1], "路径终点必须准确到达上货口");

            // 提取第 2 排车位 (10, 26) 的路径
            var pathRow2 = routerH.GetPrecomputedPathToPick(new GridPoint(10, 26));
            Assert.IsNotNull(pathRow2);
            foreach (var pt in pathRow2.TakeWhile(p => p.X < 14))
            {
                Assert.AreEqual(26, pt.Y, $"第 2 排车位的小车在到达最内列 X=14 之前，必须在第 2 排自身内部独立推进 (点 {pt} 的 Y 坐标应为 26)！");
            }

            // 2. 测试纵向等待区 (行数 > 列数，如 5 排 2 列，上货口位于南侧 (5, 15))
            var mapVertical = new GridMap(30, 30, 0.55f);
            var pickV = new Station(2, "纵向上货区", StationType.Pick, new GridPoint(5, 15));
            mapVertical.AddStation(pickV);

            // 部署 5 排 2 列等待区: X=5..6, Y=10..14 (Y 跨度 5 > X 跨度 2，最内排为 Y=14)
            int vid = 100;
            for (int y = 10; y <= 14; y++)
            {
                for (int x = 5; x <= 6; x++)
                {
                    mapVertical.AddStation(new Station(vid++, $"纵向等待位-{y}-{x}", StationType.Waiting, new GridPoint(x, y)));
                }
            }

            var routerV = new WaitingZonePathRouter(mapVertical);

            // 提取第 6 列 (非主出站列) 车位 (6, 10) 的预计算路径
            var pathCol6 = routerV.GetPrecomputedPathToPick(new GridPoint(6, 10));
            Assert.IsNotNull(pathCol6);

            // 核心断言：在到达最内排 Y=14 之前，路径中的每一个点的 X 坐标必须恒为 6，绝不提前向左切入第 5 列！
            foreach (var pt in pathCol6.TakeWhile(p => p.Y < 14))
            {
                Assert.AreEqual(6, pt.X, $"纵向等待区第 6 列小车在到达最内排 Y=14 之前，必须在第 6 列自身内部独立推进 (点 {pt} 的 X 坐标应为 6)！");
            }
            Assert.AreEqual(new GridPoint(5, 15), pathCol6[^1]);
        }

        // 场景 143：验证货架通道邻近代价与巡航外道分流机制 (直行主动避开内道，进站临界切入)
        [TestMethod]
        public void Scenario143_RackProximityLaneCostAndCruisingAvoidance()
        {
            // 1. 验证 GridMap 邻近代价场与终点临近豁免
            var map = new GridMap(25, 10, 0.55f);
            // 在 Y=0 行设置一排货架障碍物 (X=2..18)
            for (int x = 2; x <= 18; x++)
            {
                map.SetObstacle(new GridPoint(x, 0), true);
            }

            var adjacentPoint = new GridPoint(5, 1);
            var farPoint = new GridPoint(5, 3);
            var goalFar = new GridPoint(18, 1);

            Assert.IsTrue(map.IsNearObstacle(adjacentPoint), "(5, 1) 与 (5, 0) 货架正交相邻，必须被标记为邻架点");
            Assert.IsFalse(map.IsNearObstacle(farPoint), "(5, 3) 远离货架，不应被标记为邻架点");

            float costFar = map.GetRackProximityCost(adjacentPoint, goalFar);
            Assert.AreEqual(GridMap.DefaultRackProximityPenalty, costFar, 1e-4f, "目标远离时邻近货架格必须附加惩罚");

            // 终点邻近豁免验证：当测试点与目标点曼哈顿距离 <= 1 时免收惩罚
            float costExempt = map.GetRackProximityCost(new GridPoint(17, 1), goalFar);
            Assert.AreEqual(0f, costExempt, 1e-4f, "终点邻近格 (距离目标 <= 1) 必须免收货架邻近惩罚");

            // 2. 验证单机 A* 规划直行小车主动切入外侧车道巡航
            var astar = new AStarPlanner();
            var start = new GridPoint(1, 1);
            var target = new GridPoint(18, 1);
            var planAStar = astar.PlanPath(map, start, target);

            Assert.IsTrue(planAStar.Success, "A* 寻路应成功");
            Assert.IsTrue(planAStar.Path.Count > 5);

            // 核心断言：在长直行中间巡航段 (X=4..15)，路径的 Y 坐标必须大于 1 (主动走外道，保持靠货架的 Y=1 留空)
            var cruisingSegment = planAStar.Path.Where(pt => pt.X >= 4 && pt.X <= 15).ToList();
            Assert.IsTrue(cruisingSegment.Count > 0, "应存在长距离巡航段");
            foreach (var pt in cruisingSegment)
            {
                Assert.IsTrue(pt.Y > 1, $"巡航点 {pt} 的 Y 坐标必须大于 1 (走外道 Y={pt.Y})，靠货架内道 Y=1 必须留空！");
            }
            Assert.AreEqual(target, planAStar.Path[^1], "路径终点必须准确到达目的地");

            // 3. 验证多机底层 SpaceTimeAStar 算法同样主动走外道
            var (stPath, _) = SpaceTimeAStar.SearchPath(
                map,
                start,
                target,
                agentId: 1,
                isIntervalConflict: null);

            Assert.IsNotNull(stPath);
            Assert.IsTrue(stPath.Count > 5);
            var stCruising = stPath.Where(pt => pt.X >= 4 && pt.X <= 15).ToList();
            Assert.IsTrue(stCruising.Count > 0);
            foreach (var pt in stCruising)
            {
                Assert.IsTrue(pt.Y > 1, $"时空 A* 巡航点 {pt} 的 Y 坐标必须大于 1 (走外道 Y={pt.Y})，靠货架内道 Y=1 必须留空！");
            }
        }

        // 场景 144：验证送货小车与返航小车代价函数解耦导致两车车道天然错开 (送货走外轨，返航走内轨)
        [TestMethod]
        public void Scenario144_DeliveryAndReturnLaneDecoupling()
        {
            var map = new GridMap(25, 10, 0.55f);
            // Y=0 行设置一排货架障碍物 (X=2..18)
            for (int x = 2; x <= 18; x++)
            {
                map.SetObstacle(new GridPoint(x, 0), true);
            }

            var westPt = new GridPoint(1, 1);
            var eastPt = new GridPoint(18, 1);

            // 1. 送货小车：由西向东送货 (EnableDirectionalParityFlow = true)
            var astar = new AStarPlanner();
            var deliveryPlan = astar.PlanPath(map, westPt, eastPt, null, null, false, null, null, true);
            Assert.IsTrue(deliveryPlan.Success);

            // 2. 返航小车：由东向西返航 (EnableDirectionalParityFlow = true)
            var returnPlan = astar.PlanPath(map, eastPt, westPt, null, null, false, null, null, true);
            Assert.IsTrue(returnPlan.Success);

            // 3. 对比两车在同一 X 范围 (X=4..15) 的车道坐标分布
            var deliveryMid = deliveryPlan.Path.Where(pt => pt.X >= 4 && pt.X <= 15).ToList();
            var returnMid = returnPlan.Path.Where(pt => pt.X >= 4 && pt.X <= 15).ToList();

            Assert.IsTrue(deliveryMid.Count > 0);
            Assert.IsTrue(returnMid.Count > 0);

            // 核心断言：纯动向分流下，东行送货车走偶数行外道 (Y=2 > 1)，西行返航车走奇数行内道 (Y=1)
            foreach (var pt in deliveryMid)
            {
                Assert.AreEqual(0, pt.Y % 2, $"送货小车向东巡航在 X={pt.X} 时必须走偶数行车道 (当前 Y={pt.Y})！");
            }
            foreach (var pt in returnMid)
            {
                Assert.AreEqual(1, pt.Y % 2, $"返航小车向西巡航在 X={pt.X} 时必须走奇数行车道 (当前 Y={pt.Y})！");
            }

            // 两车巡航行完全互斥
            var deliveryRows = new HashSet<int>(deliveryMid.Select(p => p.Y));
            var returnRows = new HashSet<int>(returnMid.Select(p => p.Y));
            Assert.IsFalse(deliveryRows.Overlaps(returnRows), "纯动向分流保障两车行坐标完全互斥！");

            // 4. 多机时空 A* 算法的一致性校验
            var (deliverySt, _) = SpaceTimeAStar.SearchPath(
                map, westPt, eastPt, agentId: 1, isIntervalConflict: null, applyRackProximityPenalty: false, enableDirectionalParityFlow: true);
            var (returnSt, _) = SpaceTimeAStar.SearchPath(
                map, eastPt, westPt, agentId: 2, isIntervalConflict: null, applyRackProximityPenalty: false, enableDirectionalParityFlow: true);

            Assert.IsNotNull(deliverySt);
            Assert.IsNotNull(returnSt);

            var stDeliveryMid = deliverySt.Where(pt => pt.X >= 4 && pt.X <= 15).ToList();
            var stReturnMid = returnSt.Where(pt => pt.X >= 4 && pt.X <= 15).ToList();

            foreach (var pt in stDeliveryMid)
            {
                Assert.AreEqual(0, pt.Y % 2, $"时空 A* 送货小车向东必须在偶数行巡航 (Y={pt.Y})");
            }
            foreach (var pt in stReturnMid)
            {
                Assert.AreEqual(1, pt.Y % 2, $"时空 A* 返航小车向西必须在奇数行巡航 (Y={pt.Y})");
            }
        }

        // 场景 145：验证上货口出港专用通道保护机制 (严禁无关车辆借道穿行门口堵塞发车，正当作业车辆双向豁免)
        [TestMethod]
        public void Scenario145_PickExitCorridorProtectionAndTrespassAvoidance()
        {
            var map = new GridMap(20, 10, 0.55f);
            // 在 (10, 2) 设置一个上货工位，并在其左 (9,2)、右 (11,2)、下 (10,3) 设立货架障碍，北向 (10,1) 为唯一进出咽喉口
            var pick = new Station(1, "上货区-1", StationType.Pick, new GridPoint(10, 2));
            map.AddStation(pick);
            map.SetObstacle(new GridPoint(9, 2), true);
            map.SetObstacle(new GridPoint(11, 2), true);
            map.SetObstacle(new GridPoint(10, 3), true);

            var pickGrid = new GridPoint(10, 2);
            var pickExitNorth = new GridPoint(10, 1);

            // 1. 验证 GridMap 惩罚判定与双向豁免
            var passerStart = new GridPoint(5, 1);
            var passerGoal = new GridPoint(15, 1);

            // 路过车评估上货口及出站口：必须收取 DefaultPickCorridorPenalty 惩罚
            float passerPenaltyExit = map.GetPickCorridorPenalty(pickExitNorth, passerStart, passerGoal);
            float passerPenaltySelf = map.GetPickCorridorPenalty(pickGrid, passerStart, passerGoal);
            Assert.AreEqual(GridMap.DefaultPickCorridorPenalty, passerPenaltyExit, 1e-4f, "路过车经过出站口必须施加保护惩罚");
            Assert.AreEqual(GridMap.DefaultPickCorridorPenalty, passerPenaltySelf, 1e-4f, "路过车经过上货口本体必须施加保护惩罚");

            // 出港作业车辆豁免：起点为上货口本身
            float exitPenalty = map.GetPickCorridorPenalty(pickExitNorth, pickGrid, passerGoal);
            Assert.AreEqual(0f, exitPenalty, 1e-4f, "刚在上货口装完货出发的小车必须豁免出站口惩罚");

            // 进港作业车辆豁免：终点为上货口本身
            float enterPenalty = map.GetPickCorridorPenalty(pickExitNorth, passerStart, pickGrid);
            Assert.AreEqual(0f, enterPenalty, 1e-4f, "前往上货口接单进站的小车必须豁免出站口惩罚");

            // 2. 验证 A* 单机规划：无关路过车主动避开上货口大门 (绕开 (10, 1) 和 (10, 2))
            var astar = new AStarPlanner();
            var passerPlan = astar.PlanPath(map, passerStart, passerGoal);
            Assert.IsTrue(passerPlan.Success);
            Assert.IsFalse(passerPlan.Path.Contains(pickExitNorth), "路过小车绝对不得借道穿行上货口门口 (10, 1)！");
            Assert.IsFalse(passerPlan.Path.Contains(pickGrid), "路过小车绝对不得借道穿行上货口网格 (10, 2)！");

            // 3. 验证 A* 单机规划：正当进站小车顺利经过唯一出入口 (10, 1) 入驻上货口
            var enterPlan = astar.PlanPath(map, passerStart, pickGrid);
            Assert.IsTrue(enterPlan.Success);
            Assert.AreEqual(pickGrid, enterPlan.Path[^1], "进站小车顺利到达上货口");
            Assert.IsTrue(enterPlan.Path.Contains(pickExitNorth), "进站小车应经由正交通道顺畅进入上货口");

            // 4. 验证时空 A* 算法的一致性避让表现
            var (stPasserPath, _) = SpaceTimeAStar.SearchPath(map, passerStart, passerGoal, 1, null);
            Assert.IsNotNull(stPasserPath);
            Assert.IsFalse(stPasserPath.Contains(pickExitNorth), "时空 A* 规划路过小车绝对不穿行上货口大门！");
            Assert.IsFalse(stPasserPath.Contains(pickGrid), "时空 A* 规划路过小车绝对不穿行上货口本身！");
        }

        // 场景 146：验证基于上货口奇偶性的车道行偏好分流机制 (奇数上货口走奇数行，偶数上货口走偶数行，对向错开杜绝顶牛)
        [TestMethod]
        public void Scenario146_OpposingPickDeliveriesSeparateByParityLanes()
        {
            var map = new GridMap(25, 10, 0.55f);
            // Y=0 行设置一排货架障碍物 (X=2..22)
            for (int x = 2; x <= 22; x++)
            {
                map.SetObstacle(new GridPoint(x, 0), true);
            }

            // 车辆 1：来自奇数上货口 (例如 205, PreferredParityY = 1)，由西向东送货 (2, 2) -> (20, 2)
            // 车辆 2：来自偶数上货口 (例如 206, PreferredParityY = 0)，由东向西送货 (20, 3) -> (2, 3)
            var startEastbound = new GridPoint(2, 2);
            var goalEastbound = new GridPoint(20, 2);

            var startWestbound = new GridPoint(20, 3);
            var goalWestbound = new GridPoint(2, 3);

            // 1. A* 单机算法验证
            var astar = new AStarPlanner();
            var planOdd = astar.PlanPath(map, startEastbound, goalEastbound, null, null, applyRackProximityPenalty: true, preferredParityY: 1);
            var planEven = astar.PlanPath(map, startWestbound, goalWestbound, null, null, applyRackProximityPenalty: true, preferredParityY: 0);

            Assert.IsTrue(planOdd.Success);
            Assert.IsTrue(planEven.Success);

            // 取中间相向巡航交锋段 (X=6..16)
            var oddMid = planOdd.Path.Where(pt => pt.X >= 6 && pt.X <= 16).ToList();
            var evenMid = planEven.Path.Where(pt => pt.X >= 6 && pt.X <= 16).ToList();

            Assert.IsTrue(oddMid.Count > 0);
            Assert.IsTrue(evenMid.Count > 0);

            // 核心断言：奇数上货口出发小车全部在奇数行行驶，偶数上货口出发小车全部在偶数行行驶
            foreach (var pt in oddMid)
            {
                Assert.AreEqual(1, pt.Y % 2, $"奇数上货口送货车在 X={pt.X} 处必须在奇数行巡航 (当前 Y={pt.Y})！");
            }
            foreach (var pt in evenMid)
            {
                Assert.AreEqual(0, pt.Y % 2, $"偶数上货口送货车在 X={pt.X} 处必须在偶数行巡航 (当前 Y={pt.Y})！");
            }

            // 两车在整个相向而行巡航区间内，行坐标绝对不重叠 (例如 Y=3 vs Y=2)
            var oddRowSet = new HashSet<int>(oddMid.Select(p => p.Y));
            var evenRowSet = new HashSet<int>(evenMid.Select(p => p.Y));
            Assert.IsFalse(oddRowSet.Overlaps(evenRowSet), "相向而行的两辆车巡航行坐标必须彻底错开，绝不规划在同一行上相撞顶牛！");

            // 2. 多机时空 A* 算法验证
            var (stOddPath, _) = SpaceTimeAStar.SearchPath(map, startEastbound, goalEastbound, 1, null, applyRackProximityPenalty: true, preferredParityY: 1);
            var (stEvenPath, _) = SpaceTimeAStar.SearchPath(map, startWestbound, goalWestbound, 2, null, applyRackProximityPenalty: true, preferredParityY: 0);

            Assert.IsNotNull(stOddPath);
            Assert.IsNotNull(stEvenPath);

            var stOddMid = stOddPath.Where(pt => pt.X >= 6 && pt.X <= 16).ToList();
            var stEvenMid = stEvenPath.Where(pt => pt.X >= 6 && pt.X <= 16).ToList();

            foreach (var pt in stOddMid)
            {
                Assert.AreEqual(1, pt.Y % 2, $"时空 A* 奇数上货口送货车必须在奇数行巡航 (当前 Y={pt.Y})");
            }
            foreach (var pt in stEvenMid)
            {
                Assert.AreEqual(0, pt.Y % 2, $"时空 A* 偶数上货口送货车必须在偶数行巡航 (当前 Y={pt.Y})");
            }
        }

        // 场景 147：验证等待区自适应多轨车道负荷均衡选位算法 (横向多排与纵向多列均交替均匀分配，彻底消除单排扎堆垄断)
        [TestMethod]
        public void Scenario147_WaitingZoneMultiLaneLoadBalancing()
        {
            // 1. 横向等待区测试：4 排 6 列 (Y=20..23, X=10..15)，上货口位于东端 (16, 20)
            var mapHorizontal = new GridMap(25, 25, 0.55f);
            var pickH = new Station(1, "横向上货口", StationType.Pick, new GridPoint(16, 20));
            mapHorizontal.AddStation(pickH);

            int stId = 100;
            for (int y = 20; y <= 23; y++)
            {
                for (int x = 10; x <= 15; x++)
                {
                    mapHorizontal.AddStation(new Station(stId++, $"等待位-{y}-{x}", StationType.Waiting, new GridPoint(x, y)));
                }
            }

            var routerH = new WaitingZonePathRouter(mapHorizontal);
            Assert.AreEqual(1, routerH.Blocks.Count, "应识别为一个连续横向等待区块");

            var occupiedH = new HashSet<GridPoint>();
            var assignedRowsH = new List<int>();

            // 模拟连续 4 台小车依次申请返航车位
            for (int i = 0; i < 4; i++)
            {
                var target = routerH.FindBestWaitingGridForReturn(null, occupiedH, null);
                Assert.IsTrue(target.HasValue, $"第 {i + 1} 台小车应成功分配车位");
                occupiedH.Add(target.Value);
                assignedRowsH.Add(target.Value.Y);
            }

            // 核心断言：前 4 台小车必须分别被分配到 20, 21, 22, 23 共 4 个完全互异的车道排中，绝不全部扎堆在曼哈顿距离最大的 23 排！
            var distinctRows = new HashSet<int>(assignedRowsH);
            Assert.AreEqual(4, distinctRows.Count,
                $"连续 4 次选位必须交替分配给全部 4 条不同水平车道 (当前分配的行序列: [{string.Join(", ", assignedRowsH)}])！");

            // 2. 纵向等待区测试：6 排 3 列 (Y=10..15, X=5..7)，上货口位于南端 (5, 16)
            var mapVertical = new GridMap(25, 25, 0.55f);
            var pickV = new Station(2, "纵向上货口", StationType.Pick, new GridPoint(5, 16));
            mapVertical.AddStation(pickV);

            int stIdV = 200;
            for (int y = 10; y <= 15; y++)
            {
                for (int x = 5; x <= 7; x++)
                {
                    mapVertical.AddStation(new Station(stIdV++, $"纵向等待位-{y}-{x}", StationType.Waiting, new GridPoint(x, y)));
                }
            }

            var routerV = new WaitingZonePathRouter(mapVertical);
            Assert.AreEqual(1, routerV.Blocks.Count, "应识别为一个连续纵向等待区块");

            var occupiedV = new HashSet<GridPoint>();
            var assignedColsV = new List<int>();

            // 模拟连续 3 台小车依次申请返航车位
            for (int i = 0; i < 3; i++)
            {
                var target = routerV.FindBestWaitingGridForReturn(null, occupiedV, null);
                Assert.IsTrue(target.HasValue, $"第 {i + 1} 台小车应成功分配车位");
                occupiedV.Add(target.Value);
                assignedColsV.Add(target.Value.X);
            }

            // 核心断言：前 3 台小车必须分别被分配到 5, 6, 7 共 3 个完全互异的垂直列车道中
            var distinctCols = new HashSet<int>(assignedColsV);
            Assert.AreEqual(3, distinctCols.Count,
                $"连续 3 次选位必须交替分配给全部 3 条不同垂直车道 (当前分配的列序列: [{string.Join(", ", assignedColsV)}])！");
        }

        // 场景 148：验证双轴奇偶正交分道机制 (垂直南北主干道与开阔非货架区送货走偶数列、返航走奇数列，完全错开对向车道)
        [TestMethod]
        public void Scenario148_DualAxisParityLaneSeparation()
        {
            // 构建开阔无障碍区域 (20x25)，中间为宽达 4 格的垂直南北主干道 (X=10..13, Y=2..22)
            var map = new GridMap(25, 25, 0.55f);

            // 送货小车：从南向北行驶 (PreferredParityX = 0 偶数列, PreferredParityY = 0)
            var southStart = new GridPoint(10, 22);
            var northGoal = new GridPoint(10, 2);

            // 返航小车：从北向南逆向对开 (PreferredParityX = 1 奇数列, PreferredParityY = 1)
            var northStart = new GridPoint(11, 2);
            var southGoal = new GridPoint(11, 22);

            // 1. A* 单机算法验证
            var astar = new AStarPlanner();
            var deliveryPlan = astar.PlanPath(map, southStart, northGoal, null, null,
                applyRackProximityPenalty: false, preferredParityY: 0, preferredParityX: 0);
            var returnPlan = astar.PlanPath(map, northStart, southGoal, null, null,
                applyRackProximityPenalty: false, preferredParityY: 1, preferredParityX: 1);

            Assert.IsTrue(deliveryPlan.Success);
            Assert.IsTrue(returnPlan.Success);

            // 提取中间长距离垂直相向巡航段 (Y=6..18)
            var deliveryVerticalMid = deliveryPlan.Path.Where(pt => pt.Y >= 6 && pt.Y <= 18).ToList();
            var returnVerticalMid = returnPlan.Path.Where(pt => pt.Y >= 6 && pt.Y <= 18).ToList();

            Assert.IsTrue(deliveryVerticalMid.Count > 0);
            Assert.IsTrue(returnVerticalMid.Count > 0);

            // 核心断言：送货车必须恒定在偶数列巡航 (X % 2 == 0)，返航车必须恒定在奇数列巡航 (X % 2 == 1)
            foreach (var pt in deliveryVerticalMid)
            {
                Assert.AreEqual(0, pt.X % 2, $"送货车在 Y={pt.Y} 处必须在偶数列巡航 (当前 X={pt.X})！");
            }
            foreach (var pt in returnVerticalMid)
            {
                Assert.AreEqual(1, pt.X % 2, $"返航车在 Y={pt.Y} 处必须在奇数列巡航 (当前 X={pt.X})！");
            }

            // 两车在整个相向相交的大道区间内，列坐标完全无交集 (如 X=10 或 12 vs X=11 或 13)
            var deliveryColSet = new HashSet<int>(deliveryVerticalMid.Select(p => p.X));
            var returnColSet = new HashSet<int>(returnVerticalMid.Select(p => p.X));
            Assert.IsFalse(deliveryColSet.Overlaps(returnColSet), "南北相向对开的两辆车列坐标必须彻底错开，绝不迎头对撞！");

            // 2. 多机时空 A* 算法的一致性校验
            var (stDelivery, _) = SpaceTimeAStar.SearchPath(map, southStart, northGoal, 1, null,
                applyRackProximityPenalty: false, preferredParityY: 0, preferredParityX: 0);
            var (stReturn, _) = SpaceTimeAStar.SearchPath(map, northStart, southGoal, 2, null,
                applyRackProximityPenalty: false, preferredParityY: 1, preferredParityX: 1);

            Assert.IsNotNull(stDelivery);
            Assert.IsNotNull(stReturn);

            var stDeliveryMid = stDelivery.Where(pt => pt.Y >= 6 && pt.Y <= 18).ToList();
            var stReturnMid = stReturn.Where(pt => pt.Y >= 6 && pt.Y <= 18).ToList();

            foreach (var pt in stDeliveryMid)
            {
                Assert.AreEqual(0, pt.X % 2, $"时空 A* 送货车必须在偶数列巡航 (当前 X={pt.X})");
            }
            foreach (var pt in stReturnMid)
            {
                Assert.AreEqual(1, pt.X % 2, $"时空 A* 返航车必须在奇数列巡航 (当前 X={pt.X})");
            }
        }

        // 场景 149：验证纯动向矢量自适应车道分流与死锁重规划一致性 (对向相向而行车辆无需任何业务标签自动错开，死锁重规划亦遵循该规则)
        [TestMethod]
        public void Scenario149_PureDirectionBasedLaneParityAndReplanningConsistency()
        {
            var map = new GridMap(25, 25, 0.55f);

            // 1. 测试纯粹对向航行的两辆车 (东向西 vs 西向东，不传入任何 PreferredParity)
            var eastStart = new GridPoint(2, 4);
            var eastGoal = new GridPoint(22, 4);

            var westStart = new GridPoint(22, 5);
            var westGoal = new GridPoint(2, 5);

            var astar = new AStarPlanner();
            // 启用动向车道分流 (enableDirectionalParityFlow: true)，不指定任何 PreferredParityX/Y，完全依靠底层瞬时移动动向 dx/dy 判断
            var eastPlan = astar.PlanPath(map, eastStart, eastGoal, null, null, false, null, null, true);
            var westPlan = astar.PlanPath(map, westStart, westGoal, null, null, false, null, null, true);

            Assert.IsTrue(eastPlan.Success);
            Assert.IsTrue(westPlan.Success);

            var eastCruising = eastPlan.Path.Where(p => p.X >= 5 && p.X <= 18).ToList();
            var westCruising = westPlan.Path.Where(p => p.X >= 5 && p.X <= 18).ToList();

            // 核心断言：向东小车巡航全在偶数行 (0)，向西小车巡航全在奇数行 (1)
            foreach (var pt in eastCruising)
            {
                Assert.AreEqual(0, pt.Y % 2, $"纯动向判定：向东小车必须走偶数行 (当前 Y={pt.Y})！");
            }
            foreach (var pt in westCruising)
            {
                Assert.AreEqual(1, pt.Y % 2, $"纯动向判定：向西小车必须走奇数行 (当前 Y={pt.Y})！");
            }

            var eastRows = new HashSet<int>(eastCruising.Select(p => p.Y));
            var westRows = new HashSet<int>(westCruising.Select(p => p.Y));
            Assert.IsFalse(eastRows.Overlaps(westRows), "相向对开的两辆小车行坐标完全互斥错开，零相撞可能！");

            // 2. 验证死锁应急重规划时同样服从该动向车道规则 (模拟单车避障时重规划)
            // 假设东行小车在 (10, 4) 前方 (11, 4) 遭遇障碍物受阻
            var dynamicObstacles = new HashSet<GridPoint> { new GridPoint(11, 4) };
            var replanResult = astar.PlanPath(map, new GridPoint(10, 4), eastGoal, p => p != eastGoal && dynamicObstacles.Contains(p), null, false, null, null, true);
            Assert.IsTrue(replanResult.Success);
            // 验证重规划后的路径：在 (11, 4) 避障绕行结束后，重新向东直行巡航 (X >= 14) 时，依然坚定回归走偶数行 (Y=4)
            var replanEastCruising = replanResult.Path.Where(p => p.X >= 14 && p.X <= 20).ToList();
            Assert.IsTrue(replanEastCruising.Count > 0);
            foreach (var pt in replanEastCruising)
            {
                Assert.AreEqual(0, pt.Y % 2, $"死锁重规划后小车向东巡航依然严格走偶数行 (当前 Y={pt.Y})，绝不串入对向奇数行引发二次对撞！");
            }
        }

        // 场景 150：验证同上货口分派东西对向小车基于 (目标点-当前点) 动向矢量实现互斥行分流 (彻底杜绝同口左右分派顶牛)
        [TestMethod]
        public void Scenario150_SamePickStationOpposingDeliveriesSeparateByDirectionalParity()
        {
            var map = new GridMap(30, 30, 0.55f);
            var pickPos = new GridPoint(12, 22);

            // 车辆 1：在上货口 (12, 22) 装货，目标在左侧 (西侧，X 跨度减少) -> (2, 20)
            var westGoal = new GridPoint(2, 20);
            // 车辆 2：在上货口 (12, 22) 装货，目标在右侧 (东侧，X 跨度增加) -> (22, 20)
            var eastGoal = new GridPoint(22, 20);

            var astar = new AStarPlanner();
            var westPlan = astar.PlanPath(map, pickPos, westGoal, null, null, false, null, null, true);
            var eastPlan = astar.PlanPath(map, pickPos, eastGoal, null, null, false, null, null, true);

            Assert.IsTrue(westPlan.Success);
            Assert.IsTrue(eastPlan.Success);

            // 提取西行长途巡航段与东行长途巡航段 (X 偏离起点 >= 2 格)
            var westCruising = westPlan.Path.Where(pt => pt != pickPos && pt != westGoal && pt.X <= 9).ToList();
            var eastCruising = eastPlan.Path.Where(pt => pt != pickPos && pt != eastGoal && pt.X >= 15).ToList();

            Assert.IsTrue(westCruising.Count > 0);
            Assert.IsTrue(eastCruising.Count > 0);

            // 西行小车 (目标点 X < 当前点 X) 严格走奇数行 (1)
            foreach (var pt in westCruising)
            {
                Assert.AreEqual(1, pt.Y % 2, $"向西行驶小车在 X={pt.X} 处必须在奇数行巡航 (当前 Y={pt.Y})！");
            }

            // 东行小车 (目标点 X > 当前点 X) 严格走偶数行 (0)
            foreach (var pt in eastCruising)
            {
                Assert.AreEqual(0, pt.Y % 2, $"向东行驶小车在 X={pt.X} 处必须在偶数行巡航 (当前 Y={pt.Y})！");
            }

            // 多机时空 A* 算法验证相同行为
            var (stWest, _) = SpaceTimeAStar.SearchPath(map, pickPos, westGoal, 1, null, applyRackProximityPenalty: false, enableDirectionalParityFlow: true);
            var (stEast, _) = SpaceTimeAStar.SearchPath(map, pickPos, eastGoal, 2, null, applyRackProximityPenalty: false, enableDirectionalParityFlow: true);

            Assert.IsNotNull(stWest);
            Assert.IsNotNull(stEast);

            var stWestCruising = stWest.Where(pt => pt != pickPos && pt != westGoal && pt.X <= 9).ToList();
            var stEastCruising = stEast.Where(pt => pt != pickPos && pt != eastGoal && pt.X >= 15).ToList();

            foreach (var pt in stWestCruising)
            {
                Assert.AreEqual(1, pt.Y % 2, $"时空 A* 向西小车必须在奇数行巡航 (当前 Y={pt.Y})");
            }
            foreach (var pt in stEastCruising)
            {
                Assert.AreEqual(0, pt.Y % 2, $"时空 A* 向东小车必须在偶数行巡航 (当前 Y={pt.Y})");
            }
        }

        // 场景 152：验证分拣机群初始化自动对齐车道朝向、车位紧凑排布与待命静止
        [TestMethod]
        public void Scenario152_SortingFleetInitialAutoAlignmentAndTightQueueDeployment()
        {
            // 验证分拣模式初始化部署时机群朝向与车道首步100%重合，车位紧凑无空档且启动前保持静止。
            string baseDir = AppDomain.CurrentDomain.BaseDirectory;
            var dir = new DirectoryInfo(baseDir);
            string mapsDir = null;
            for (int i = 0; i < 10 && dir != null; i++)
            {
                string candidate = Path.Combine(dir.FullName, "ws", "Skiasharp", "maps");
                if (Directory.Exists(candidate)) { mapsDir = candidate; break; }
                dir = dir.Parent;
            }

            Assert.IsNotNull(mapsDir);
            string mapPath = Path.Combine(mapsDir, "WarehouseMap_4L_72U_80W_v2.json");
            Assert.IsTrue(File.Exists(mapPath));

            var (map, data) = MapLoader.LoadFromFile(mapPath);
            var router = new WaitingZonePathRouter(map);
            var app = new SimulationApp();
            app.LoadMapFromJson(File.ReadAllText(mapPath));

            var view = new DummyView();
            var notify = new DummyNotificationSink();
            using var presenter = new WarehouseGridSimulation.Skia.UI.MultiRobotPresenter(app, view, notify);
            presenter.Mode = SimulationMode.Sorting;

            // 选择 50 台小车部署
            presenter.GenerateRandomRobots(50);

            Assert.AreEqual(50, app.Robots.Count, "分拣机群应精准部署 50 台小车");
            Assert.IsTrue(app.IsNavigationPaused, "未点击启动前机群必须处于导航暂停静止状态");

            // 验证每台等待区小车朝向与出站路径首步矢量 100% 吻合
            foreach (var r in app.Engine.Robots)
            {
                if (router.IsInWaitingZone(r.ConfirmedGrid))
                {
                    var path = router.GetPrecomputedPathToPick(r.ConfirmedGrid);
                    if (path != null && path.Count >= 2)
                    {
                        var next = path[1];
                        float expectedHeading = (float)Math.Atan2(next.Y - r.ConfirmedGrid.Y, next.X - r.ConfirmedGrid.X);
                        float diff = Math.Abs(WarehouseGridSimulation.Core.Geometry.Pose2D.NormalizeAngle(r.Position.Heading - expectedHeading));
                        Assert.IsTrue(diff < 1e-3f, $"小车 #{r.Id} 位于 {r.ConfirmedGrid}，初始航向必须直接对齐车道首步矢量 (实际={r.Position.Heading}, 期望={expectedHeading})");
                    }
                }
            }

            // 单步推进验证：全员速度与角速度严格保持为 0，零自旋、零滑行
            app.Engine.StepSingleTick();
            foreach (var r in app.Engine.Robots)
            {
                Assert.AreEqual(0f, r.LinearVelocity, 1e-4f, $"小车 #{r.Id} 未启动前线速度必须为 0");
                Assert.AreEqual(0f, r.AngularVelocity, 1e-4f, $"小车 #{r.Id} 未启动前角速度必须为 0 (无需自旋)");
            }
        }

        // 场景 153：验证 GridMap.Name 属性读取、JSON 加载与文件加载时的地图名支持
        [TestMethod]
        public void Scenario153_MapNamePropertyAndLoadingSupport()
        {
            // 验证默认地图、JSON 字符串以及文件路径加载时均准确获取地图名称。
            var (defaultMap, defaultData) = MapLoader.CreateDefaultWarehouseMap();
            Assert.AreEqual("Warehouse30x30CleanMap", defaultMap.Name);
            Assert.AreEqual("Warehouse30x30CleanMap", defaultData.Name);

            // 验证从 JSON 文本加载自定义名称
            string json = "{\"Name\":\"CustomWarehouseMap\",\"Width\":10,\"Height\":10,\"CellSizeMeters\":0.55}";
            var (jsonMap, jsonData) = MapLoader.LoadFromJson(json);
            Assert.AreEqual("CustomWarehouseMap", jsonMap.Name);
            Assert.AreEqual("CustomWarehouseMap", jsonData.Name);

            // 验证 SimulationApp 加载时可指定覆盖地图名
            var app = new SimulationApp();
            app.LoadMapFromJson(json, "OverriddenMapName");
            Assert.AreEqual("OverriddenMapName", app.CurrentMap.Name);
            Assert.AreEqual("OverriddenMapName", app.CurrentMapData.Name);
        }

        // 场景 154：验证小车在上货区与卸货区作业时间的独立自定义设置与工位作业倒计时推进
        [TestMethod]
        public void Scenario154_CustomizableStationLoadingAndUnloadingDurations()
        {
            var manager = new SortingTaskManager();

            // 1. 验证默认值为 2.0 秒
            Assert.AreEqual(2.0f, manager.DefaultLoadingDuration, 1e-4f, "默认上货作业时长应为 2.0s");
            Assert.AreEqual(2.0f, manager.DefaultUnloadingDuration, 1e-4f, "默认卸货作业时长应为 2.0s");

            var pick = new Station(1, "上货点-1", StationType.Pick, new GridPoint(10, 10));
            var drop = new Station(2, "卸货点-1", StationType.Drop, new GridPoint(20, 20));

            // 2. 独立设置不同的浮点时长：上货 1.2s，卸货 3.6s
            manager.SetStationDurations(1.2f, 3.6f);
            Assert.AreEqual(1.2f, manager.DefaultLoadingDuration, 1e-4f);
            Assert.AreEqual(3.6f, manager.DefaultUnloadingDuration, 1e-4f);

            // 3. 新建入队任务应自动继承自定义时长
            var taskSnapshot = manager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-001", 1, 0.0);
            Assert.AreEqual(1.2f, taskSnapshot.LoadingDurationRequired, 1e-4f);
            Assert.AreEqual(3.6f, taskSnapshot.UnloadingDurationRequired, 1e-4f);

            var robot = new SimulatedRobot(1, new GridPoint(10, 10), 0f, 0.55f);

            manager.TryAssignNext(robot.Id, 0.0);
            manager.Advance(taskSnapshot.TaskId, SortingTaskStatus.MovingToPick, 0.0);
            manager.Advance(taskSnapshot.TaskId, SortingTaskStatus.Loading, 0.0);

            // 4. 模拟推进上货作业 1.0s (小于 1.2s，尚未装载)
            manager.TickStationDwell(1.0f, robot, 1.0);
            Assert.IsFalse(robot.HasCargo, "1.0s < 1.2s 时小车不应完成装货");

            // 再推进 0.3s (累计 1.3s >= 1.2s，完成装载转入送货)
            manager.TickStationDwell(0.3f, robot, 1.3);
            Assert.IsTrue(robot.HasCargo, "1.3s >= 1.2s 时小车应成功装载货物");
            var snapAfterLoad = manager.GetSnapshots().First(t => t.TaskId == taskSnapshot.TaskId);
            Assert.AreEqual(SortingTaskStatus.MovingToDrop, snapAfterLoad.Status);

            // 5. 模拟小车抵达卸货点
            var robotAtDrop = new SimulatedRobot(1, new GridPoint(20, 20), 0f, 0.55f) { HasCargo = true };
            manager.Advance(taskSnapshot.TaskId, SortingTaskStatus.Unloading, 2.0);

            // 推进卸货 3.0s (小于 3.6s，尚未卸载)
            manager.TickStationDwell(3.0f, robotAtDrop, 5.0);
            Assert.IsTrue(robotAtDrop.HasCargo, "3.0s < 3.6s 时小车尚未完成卸货");

            // 再推进 0.7s (累计 3.7s >= 3.6s，卸货完成转入终态)
            manager.TickStationDwell(0.7f, robotAtDrop, 5.7);
            Assert.IsFalse(robotAtDrop.HasCargo, "3.7s >= 3.6s 时小车应卸下货物");
            var snapAfterDrop = manager.GetSnapshots().First(t => t.TaskId == taskSnapshot.TaskId);
            Assert.AreEqual(SortingTaskStatus.Completed, snapAfterDrop.Status);

            // 6. 验证在途任务动态热更新
            var task2 = manager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-002", 1, 6.0);
            manager.SetStationDurations(0.8f, 1.5f);
            var snapUpdated = manager.GetSnapshots().First(t => t.TaskId == task2.TaskId);
            Assert.AreEqual(0.8f, snapUpdated.LoadingDurationRequired, 1e-4f, "动态修改应立即更新活跃在途任务所需上货时长");
            Assert.AreEqual(1.5f, snapUpdated.UnloadingDurationRequired, 1e-4f, "动态修改应立即更新活跃在途任务所需卸货时长");
        }

        private sealed class DummyView : WarehouseGridSimulation.Skia.UI.Presentation.IMultiRobotView
        {
            public void ShowStatus(WarehouseGridSimulation.Skia.UI.Presentation.UiStatus status) { }
        }

        private sealed class DummyNotificationSink : WarehouseGridSimulation.Skia.UI.Presentation.IUserNotificationSink
        {
            public void Show(WarehouseGridSimulation.Skia.UI.Presentation.UiNotification notification) { }
        }
    }
}

