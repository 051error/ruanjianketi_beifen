using System.Collections.Generic;
using System.Linq;
using System.Threading;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Robots;

namespace WarehouseGridSimulation.Tests
{
    [TestClass]
    public class SimulationEngineTests
    {
        [TestMethod]
        public void Scenario7_PauseStopsAdvancement_StepAdvancesSingleTick()
        {
            // 验证暂停后常规步进不推进物理时间且单步精确推进一个 Tick。
            // timeAfterStart: 启动后的仿真时间；tickAfterStart: 启动后的 Tick 计数。
            var map = new GridMap(10, 10, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { FixedDeltaTime = 0.1f });
            var robot = new SimulatedRobot(1, new GridPoint(1, 1), 0f, 0.55f);
            engine.AddRobot(robot);

            engine.Start();
            engine.Step();
            float timeAfterStart = engine.SimulationTime;
            long tickAfterStart = engine.Tick;

            engine.Pause();
            engine.Step();
            Assert.AreEqual(timeAfterStart, engine.SimulationTime, "暂停后常规 Step 不应推进仿真时间");
            Assert.AreEqual(tickAfterStart, engine.Tick, "暂停后常规 Step 不应推进 Tick");

            engine.StepSingleTick();
            Assert.AreEqual(timeAfterStart + 0.1f, engine.SimulationTime, 1e-4, "单步应精确推进一个 FixedDeltaTime");
            Assert.AreEqual(tickAfterStart + 1, engine.Tick, "单步应精确增加 1 个 Tick");
        }

        [TestMethod]
        public void Scenario8_HeadlessExecutionWithoutUi()
        {
            // 验证无任何 UI 环境下纯核心静默调度与快照生成。
            // snapshot: 无头运行产生的快照对象。
            var app = new SimulationApp();
            Assert.IsNotNull(app.CurrentMap);

            var snapshot = app.RunHeadless(30);

            Assert.IsNotNull(snapshot);
            Assert.AreEqual(30, snapshot.Tick);
            Assert.IsTrue(snapshot.SimulationTime > 0f);
            Assert.IsNotNull(snapshot.Robots);
            Assert.IsTrue(snapshot.Robots.Count > 0);
        }

        [TestMethod]
        public void Scenario10_AppControlApiAndTaskCreation()
        {
            // 验证 SimulationApp 启动、暂停、继续、单步、重置与添加任务的响应性。
            // taskCountBefore: 添加任务前的数量；created: 创建任务结果；tickBefore: 单步前的 Tick。
            var app = new SimulationApp();

            app.Start();
            Assert.IsTrue(app.Engine.IsRunning, "调用 Start 后引擎应处于 Running 状态");
            Assert.IsFalse(app.Engine.IsPaused, "调用 Start 后引擎不应处于 Paused 状态");

            app.Pause();
            Assert.IsTrue(app.Engine.IsPaused, "调用 Pause 后引擎应处于 Paused 状态");

            app.Resume();
            Assert.IsFalse(app.Engine.IsPaused, "调用 Resume 后引擎应恢复非 Paused 状态");

            int taskCountBefore = app.Engine.TaskManager.Tasks.Count;
            bool created = app.CreateRandomTask();
            Assert.IsTrue(created, "应成功创建随机运输任务");
            Assert.AreEqual(taskCountBefore + 1, app.Engine.TaskManager.Tasks.Count, "任务列表应立即增加新任务");

            long tickBefore = app.Engine.Tick;
            app.Step();
            Assert.AreEqual(tickBefore + 1, app.Engine.Tick, "调用 Step 后 Tick 应立即加 1");

            app.Reset();
            Assert.IsFalse(app.Engine.IsRunning, "调用 Reset 后引擎应重置为未启动状态");
            Assert.AreEqual(0, app.Engine.Tick, "调用 Reset 后 Tick 应重置为 0");
        }

        [TestMethod]
        public void Scenario15_HeadlessNavigateRobotAndArrival()
        {
            // 验证无界面环境下单机导航外观接口的寻路、下发与平稳停靠到站。
            // navResult: 导航结果对象；mc: 运动控制器。
            var app = new SimulationApp();
            var target = new GridPoint(15, 25);

            var navResult = app.NavigateRobot(1, target);
            Assert.IsTrue(navResult.Success, "无 UI 调度单机导航应成功规划并启动");
            Assert.IsTrue(navResult.Path.Count > 1, "规划生成的路径应包含多个节点");
            Assert.IsTrue(app.Engine.IsRunning, "下发导航路径后仿真引擎应自动处于运行状态");

            var mc = app.Engine.GetMotionController(1);
            Assert.IsNotNull(mc, "运动控制器应成功绑定");
            Assert.IsTrue(mc.HasPath, "运动控制器应接收到规划路径");

            app.RunHeadless(40);

            var r = app.Engine.GetRobot(1);
            Assert.IsNotNull(r);
            Assert.AreEqual(target, r.ConfirmedGrid, "机器人应在仿真步长推进后精确到达目标网格中心");
            Assert.IsTrue(mc.IsPathCompleted, "到达目标后控制器路径完成标志应为 true");
            Assert.IsTrue(r.LinearVelocity <= r.Config.SpeedTolerance, "到达后线速度应满足停靠容差");
        }

        [TestMethod]
        public void Scenario49_EngineBackgroundWorkerThreadAutonomousAdvancement()
        {
            // 验证引擎调用 Start 后后台独立线程自主推进物理时钟并持续发布快照。
            // snapshotPublishedCount: 已发布快照计数。
            using var engine = new SimulationEngine(new GridMap(10, 10, 0.55f), new SimulationConfig
            {
                FixedDeltaTime = 0.02f,
                EnableBackgroundWorker = true
            });

            var r = new SimulatedRobot(1, new GridPoint(1, 1), 0f, 0.55f);
            engine.AddRobot(r);
            engine.ReservationManager.RegisterRobotInitialGrid(1, new GridPoint(1, 1));

            long snapshotPublishedCount = 0;
            engine.SnapshotPublished += s => Interlocked.Increment(ref snapshotPublishedCount);

            engine.Start();

            Thread.Sleep(150);

            engine.Pause();

            Assert.IsTrue(engine.Tick > 0, "引擎后台工作线程必须已自主推进若干 Tick");
            Assert.IsTrue(engine.SimulationTime > 0f, "仿真物理时间必须已由后台线程自主推进");
            Assert.IsTrue(Interlocked.Read(ref snapshotPublishedCount) > 0, "后台线程必须已持续向外部安全发布最新快照");
            Assert.IsNotNull(engine.LatestSnapshot, "权威最新快照必须非空");
        }

        [TestMethod]
        public void SimulationSpeedMultiplier_UsesAllowedValuesAndPreservesFixedStep()
        {
            // 验证仿真倍率仅接受预设值且不修改固定物理步长。
            var app = new SimulationApp();
            float fixedStep = app.Status.FixedDeltaTime;

            app.SetSimulationSpeedMultiplier(5f);
            Assert.AreEqual(5f, app.Status.RequestedSpeedMultiplier);
            Assert.AreEqual(fixedStep, app.Status.FixedDeltaTime);

            app.SetSimulationSpeedMultiplier(3f);
            Assert.AreEqual(1f, app.Status.RequestedSpeedMultiplier, "非预设倍率必须安全回退为 1×");
            Assert.AreEqual(fixedStep, app.Status.FixedDeltaTime);
        }

        [TestMethod]
        public void SimulationTimeDispatch_CreatesTasksAtFixedSimulationIntervals()
        {
            // 验证容量测试投放器只在达到指定仿真时间间隔后创建新任务。
            var app = new SimulationApp();
            app.SetBackgroundWorkerEnabled(false);
            app.CurrentMode = SimulationMode.Sorting;
            app.Engine.SortingCoordinator.SetEnabled(true);
            app.SetSimulationTimeDispatch(true, 2.5);

            app.RunHeadless(24);
            Assert.AreEqual(0, app.SimulationTimeDispatchedCount);
            app.RunHeadless(1);
            Assert.AreEqual(1, app.SimulationTimeDispatchedCount);
            app.RunHeadless(25);
            Assert.AreEqual(2, app.SimulationTimeDispatchedCount);

            app.SetSimulationTimeDispatch(false);
            app.RunHeadless(50);
            Assert.AreEqual(0, app.SimulationTimeDispatchedCount, "关闭投放器后统计与任务投放必须停止");
        }

        [TestMethod]
        public void SimulationTimeDispatch_RoundRobinsAcrossMultiplePickStations()
        {
            // 验证仿真时间投放会在多个上货口和卸货口之间轮询创建任务。
            string mapJson = @"{
                ""Name"": ""MultiPickDispatch"",
                ""Width"": 20,
                ""Height"": 20,
                ""CellSizeMeters"": 0.55,
                ""Obstacles"": [],
                ""Stations"": [
                    { ""Id"": 1, ""Name"": ""上货区-A"", ""Type"": ""Pick"", ""X"": 5, ""Y"": 15 },
                    { ""Id"": 2, ""Name"": ""上货区-B"", ""Type"": ""Pick"", ""X"": 14, ""Y"": 15 },
                    { ""Id"": 3, ""Name"": ""卸货区-A"", ""Type"": ""Drop"", ""X"": 3, ""Y"": 3 },
                    { ""Id"": 4, ""Name"": ""卸货区-B"", ""Type"": ""Drop"", ""X"": 16, ""Y"": 3 },
                    { ""Id"": 5, ""Name"": ""等待位-A"", ""Type"": ""Waiting"", ""X"": 4, ""Y"": 15 },
                    { ""Id"": 6, ""Name"": ""等待位-B"", ""Type"": ""Waiting"", ""X"": 13, ""Y"": 15 }
                ],
                ""InitialRobots"": []
            }";
            var app = new SimulationApp();
            app.SetBackgroundWorkerEnabled(false);
            app.LoadMapFromJson(mapJson);
            app.CurrentMode = SimulationMode.Sorting;
            app.Engine.SortingCoordinator.SetEnabled(true);
            app.SetSimulationTimeDispatch(true, 0.5);

            app.RunHeadless(20);
            var tasks = app.SortingTaskManager.GetSnapshots()
                .Where(task => task.ExternalTaskId.StartsWith("SIM-TIME-"))
                .OrderBy(task => task.ExternalTaskId)
                .ToList();

            Assert.AreEqual(4, tasks.Count);
            CollectionAssert.AreEqual(new[] { "上货区-A", "上货区-B", "上货区-A", "上货区-B" }, tasks.Select(task => task.PickStationName).ToArray());
            CollectionAssert.AreEqual(new[] { "卸货区-A", "卸货区-B", "卸货区-A", "卸货区-B" }, tasks.Select(task => task.DropStationName).ToArray());
        }

        [TestMethod]
        public void Scenario67_ResetRestoresAllMapDefinedRobots()
        {
            // 验证单机复位后机群恢复为地图定义的初始机器人。
            // spawns: 批量生成配置；resetOk: 复位执行结果；initialGrid: 首车初始位置；defs: 地图初始小车定义列表。
            var app = new SimulationApp();

            var spawns = new List<RobotSpawn>();
            for (int i = 1; i <= 20; i++)
            {
                spawns.Add(new RobotSpawn(i, new GridPoint(i % 10, i / 10), 0f));
            }
            app.DeployFleet(spawns);
            Assert.AreEqual(20, app.Robots.Count, "多机机群应成功部署 20 台机器人");

            bool resetOk = app.ResetPrimaryRobotToInitialPose(out GridPoint initialGrid);
            Assert.IsTrue(resetOk, "复位应执行成功");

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
    }
}
