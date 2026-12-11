using System;
using System.Net;
using System.Net.Http;
using System.Net.Http.Json;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Tasks;
using WarehouseGridSimulation.Skia.Http;
using WarehouseGridSimulation.Wes.Models;
using WarehouseGridSimulation.Wes.Services;
using System.IO;
using System.Linq;
using WarehouseGridSimulation.Core.Traffic;
using WarehouseGridSimulation.Wes.Services.Grpc;
using TaskStatus = WarehouseGridSimulation.Core.Tasks.TaskStatus;

namespace WarehouseGridSimulation.Tests
{
    [TestClass]
    public class WesAndRcsIntegrationTests
    {
        private static readonly JsonSerializerOptions JsonOptions = new JsonSerializerOptions
        {
            PropertyNameCaseInsensitive = true
        };

        [TestMethod]
        public void WaitingZonePathRouter_MultiPickAndMultiWaitingBlockBinding_Verified()
        {
            // 1. 验证 WarehouseMap1: 2 个上货口，2 个等待区块
            string map1Path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "maps", "WarehouseMap1.json");
            if (!File.Exists(map1Path))
            {
                map1Path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "..", "..", "..", "Skiasharp", "maps", "WarehouseMap1.json");
            }
            var json1 = File.ReadAllText(map1Path);
            var (map1, _) = MapLoader.LoadFromJson(json1);

            Assert.AreEqual(2, map1.PickStations.Count(), "WarehouseMap1 必须具有 2 个上货口");
            var router1 = new WaitingZonePathRouter(map1);
            Assert.AreEqual(2, router1.Blocks.Count, "WarehouseMap1 必须聚类出 2 个独立等待区块 (左侧与右侧)");

            var leftBlock1 = router1.Blocks.First(b => b.AverageX < 15);
            var rightBlock1 = router1.Blocks.First(b => b.AverageX >= 15);

            // 验证区块绑定邻接上货口
            Assert.AreEqual(205, leftBlock1.BoundPickStation.Id, "左侧等待区块必须绑定邻接的上货口-205 (12, 22)");
            Assert.AreEqual(new GridPoint(12, 22), leftBlock1.PickGrid);
            Assert.IsTrue(leftBlock1.IsAdjacentToPick, "左侧等待区块必须与上货口-205空间 4-邻接");

            Assert.AreEqual(206, rightBlock1.BoundPickStation.Id, "右侧等待区块必须绑定邻接的上货口-206 (26, 22)");
            Assert.AreEqual(new GridPoint(26, 22), rightBlock1.PickGrid);
            Assert.IsTrue(rightBlock1.IsAdjacentToPick, "右侧等待区块必须与上货口-206空间 4-邻接");

            // 验证一次性规划好的路径：左侧全部通向 (12, 22)，右侧全部通向 (26, 22)
            foreach (var pt in leftBlock1.Grids)
            {
                var path = router1.GetPrecomputedPathToPick(pt);
                Assert.IsNotNull(path);
                Assert.IsTrue(path.Count >= 2);
                Assert.AreEqual(new GridPoint(12, 22), path[^1], "左区块各等待格路径终点必须为上货口-205");
                // 路径应该严格在左区块及上货口内
                Assert.IsTrue(path.All(p => leftBlock1.GridSet.Contains(p) || p == new GridPoint(12, 22)), "左区块上货路径必须严格局限在左区块内部");
            }

            foreach (var pt in rightBlock1.Grids)
            {
                var path = router1.GetPrecomputedPathToPick(pt);
                Assert.IsNotNull(path);
                Assert.IsTrue(path.Count >= 2);
                Assert.AreEqual(new GridPoint(26, 22), path[^1], "右区块各等待格路径终点必须为上货口-206");
                // 路径应该严格在右区块及上货口内
                Assert.IsTrue(path.All(p => rightBlock1.GridSet.Contains(p) || p == new GridPoint(26, 22)), "右区块上货路径必须严格局限在右区块内部");
            }

            // 2. 验证 WarehouseMap0: 1 个上货口，2 个等待区块
            string map0Path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "maps", "WarehouseMap0.json");
            if (!File.Exists(map0Path))
            {
                map0Path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "..", "..", "..", "Skiasharp", "maps", "WarehouseMap0.json");
            }
            var json0 = File.ReadAllText(map0Path);
            var (map0, _) = MapLoader.LoadFromJson(json0);

            Assert.AreEqual(1, map0.PickStations.Count(), "WarehouseMap0 具有 1 个上货口");
            var router0 = new WaitingZonePathRouter(map0);
            Assert.AreEqual(2, router0.Blocks.Count, "WarehouseMap0 具有 2 个独立等待区块");
            Assert.IsTrue(router0.Blocks.All(b => b.BoundPickStation.Id == 1), "WarehouseMap0 的两块等待区必须均绑定至唯一的上货口-1 (15, 25)");
            foreach (var b in router0.Blocks)
            {
                foreach (var pt in b.Grids)
                {
                    var path = router0.GetPrecomputedPathToPick(pt);
                    Assert.AreEqual(new GridPoint(15, 25), path[^1], "所有等待格路径终点必须为上货口-1");
                }
            }
        }

        [TestMethod]
        public void SortingCoordinator_MultiPickStationDispatch_AssignsTasksToCorrectQueueHeads()
        {
            string map1Path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "maps", "WarehouseMap1.json");
            if (!File.Exists(map1Path))
            {
                map1Path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "..", "..", "..", "Skiasharp", "maps", "WarehouseMap1.json");
            }
            var json1 = File.ReadAllText(map1Path);
            var (map1, _) = MapLoader.LoadFromJson(json1);

            var engine = new SimulationEngine(map1);
            var router = engine.WaitingRouter;
            Assert.AreEqual(2, router.Blocks.Count);

            var leftPick = map1.PickStations.First(s => s.Id == 205);
            var rightPick = map1.PickStations.First(s => s.Id == 206);
            var drop = map1.DropStations.First();

            // 部署 2 台机器人，分别放在左等待区出站口与右等待区出站口
            var leftExit = router.GetPrecomputedPathToPick(new GridPoint(11, 22))[^2];
            var rightExit = router.GetPrecomputedPathToPick(new GridPoint(25, 22))[^2];

            var r1 = new SimulatedRobot(1, leftExit, 0f, 0.55f) { SortingStage = SortingTaskStatus.MovingToPick };
            var r2 = new SimulatedRobot(2, rightExit, 0f, 0.55f) { SortingStage = SortingTaskStatus.MovingToPick };
            engine.SetRobots(new[] { r1, r2 });

            // 为两个上货口各生成一个任务
            engine.SortingTaskManager.Enqueue(leftPick, drop, CargoType.StandardBox, "TASK-LEFT", 1, 0.0);
            engine.SortingTaskManager.Enqueue(rightPick, drop, CargoType.StandardBox, "TASK-RIGHT", 1, 0.0);

            engine.SortingCoordinator.SetEnabled(true);
            engine.SortingCoordinator.DispatchQueueHead(engine);

            // 验证左车获取左任务与左锁，右车获取右任务与右锁
            Assert.IsNotNull(r1.CurrentTaskId);
            Assert.IsNotNull(r2.CurrentTaskId);
            var task1 = engine.SortingTaskManager.GetSnapshots().First(t => t.TaskId == r1.CurrentTaskId.Value);
            var task2 = engine.SortingTaskManager.GetSnapshots().First(t => t.TaskId == r2.CurrentTaskId.Value);

            Assert.AreEqual(leftPick.Position, task1.PickPosition, "左队首小车必须派发左上货口任务");
            Assert.AreEqual(rightPick.Position, task2.PickPosition, "右队首小车必须派发右上货口任务");

            Assert.AreEqual(1, engine.SortingTaskManager.LockManager.GetHoldingRobotId(leftPick.Id), "左上货工位锁必须由 1 号车持有");
            Assert.AreEqual(2, engine.SortingTaskManager.LockManager.GetHoldingRobotId(rightPick.Id), "右上货工位锁必须由 2 号车持有");
        }

        [TestMethod]
        public void StationAuthorizationGuard_BlocksEntryWithoutLock_AllStations()
        {
            string map1Path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "maps", "WarehouseMap1.json");
            if (!File.Exists(map1Path))
            {
                map1Path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "..", "..", "..", "Skiasharp", "maps", "WarehouseMap1.json");
            }
            var json1 = File.ReadAllText(map1Path);
            var (map1, _) = MapLoader.LoadFromJson(json1);

            var engine = new SimulationEngine(map1);
            var leftPick = map1.PickStations.First(s => s.Id == 205);
            var rightPick = map1.PickStations.First(s => s.Id == 206);

            // 未持有工位锁时，无论是 205 还是 206，均必须强行阻断进入
            Assert.IsFalse(engine.IsNavigationGridAllowed(1, leftPick.Position), "未获锁时绝对禁止驶入 205 上货口");
            Assert.IsFalse(engine.IsNavigationGridAllowed(1, rightPick.Position), "未获锁时绝对禁止驶入 206 上货口");

            // 1 号车获得 205 工位锁后，允许驶入 205，但依然绝对禁止驶入 206
            engine.SortingTaskManager.LockManager.TryAcquireLock(leftPick.Id, 1);
            Assert.IsTrue(engine.IsNavigationGridAllowed(1, leftPick.Position), "持有 205 锁后必须允许驶入 205");
            Assert.IsFalse(engine.IsNavigationGridAllowed(1, rightPick.Position), "仅持有 205 锁依然禁止驶入 206");

            // 2 号车未获得 205 锁，依然禁止驶入 205
            Assert.IsFalse(engine.IsNavigationGridAllowed(2, leftPick.Position), "未持有 205 锁的其他车辆禁止驶入 205");
        }

        [TestMethod]
        public void SortingCoordinator_StrictStationIsolation_DoesNotCrossAssignWhenOneStationEmpty()
        {
            string map1Path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "maps", "WarehouseMap1.json");
            if (!File.Exists(map1Path))
            {
                map1Path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "..", "..", "..", "Skiasharp", "maps", "WarehouseMap1.json");
            }
            var json1 = File.ReadAllText(map1Path);
            var (map1, _) = MapLoader.LoadFromJson(json1);

            var engine = new SimulationEngine(map1);
            var router = engine.WaitingRouter;

            var leftPick = map1.PickStations.First(s => s.Id == 205);
            var rightPick = map1.PickStations.First(s => s.Id == 206);
            var drop = map1.DropStations.First();

            var leftExit = router.GetPrecomputedPathToPick(new GridPoint(11, 22))[^2];
            var rightExit = router.GetPrecomputedPathToPick(new GridPoint(25, 22))[^2];

            var r1 = new SimulatedRobot(1, leftExit, 0f, 0.55f) { SortingStage = SortingTaskStatus.MovingToPick };
            var r2 = new SimulatedRobot(2, rightExit, 0f, 0.55f) { SortingStage = SortingTaskStatus.MovingToPick };
            engine.SetRobots(new[] { r1, r2 });

            // 仅向 206 上货口下发任务，205 上货口无任务
            engine.SortingTaskManager.Enqueue(rightPick, drop, CargoType.StandardBox, "TASK-RIGHT-ONLY", 1, 0.0);

            engine.SortingCoordinator.SetEnabled(true);
            engine.SortingCoordinator.DispatchQueueHead(engine);

            // 验证：1 号车（处于 205 咽喉口）绝对不得领取 206 的任务，必须继续原地待命
            Assert.IsNull(r1.CurrentTaskId, "205 无单时，205 队首小车绝对不得被派发 206 的任务");
            Assert.IsNull(engine.SortingTaskManager.LockManager.GetHoldingRobotId(leftPick.Id), "205 工位锁不得被申请占用");

            // 2 号车（处于 206 咽喉口）顺利领取 206 任务并获锁
            Assert.IsNotNull(r2.CurrentTaskId, "206 队首小车必须顺利派发任务");
            Assert.AreEqual(2, engine.SortingTaskManager.LockManager.GetHoldingRobotId(rightPick.Id));

            // 模拟 2 号车驶入 206 号上货口停稳
            var r2AtPick = new SimulatedRobot(2, rightPick.Position, 0f, 0.55f)
            {
                SortingStage = SortingTaskStatus.MovingToPick,
                CurrentTaskId = r2.CurrentTaskId
            };
            engine.SetRobots(new[] { r1, r2AtPick });

            // 推进到达与装货作业
            engine.SortingCoordinator.Tick(0.1f, 1.0, engine.Robots);
            var taskSnap = engine.SortingTaskManager.GetSnapshots().First(t => t.TaskId == r2AtPick.CurrentTaskId.Value);
            Assert.AreEqual(SortingTaskStatus.Loading, taskSnap.Status, "2 号车到达 206 号口后必须顺利进入 Loading 装货中状态");
        }

        class MockGrpcRobotMonitorClient : IGrpcRobotMonitorClient
        {
            public List<WesRobotMonitoringDto> Robots { get; set; } = new List<WesRobotMonitoringDto>();
            public Task<WesRobotListResponseDto> GetRobotStatusListAsync(CancellationToken cancellationToken = default)
            {
                return Task.FromResult(new WesRobotListResponseDto
                {
                    Success = true,
                    TotalCount = Robots.Count,
                    Robots = Robots
                });
            }
        }

        [TestMethod]
        public async Task ContinuousDispatchService_SelectPickStation_OneToOneBlock_DispatchesEvenlyWithoutStarvation()
        {
            string map1Path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "maps", "WarehouseMap1.json");
            if (!File.Exists(map1Path))
            {
                map1Path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "..", "..", "..", "Skiasharp", "maps", "WarehouseMap1.json");
            }
            var json1 = File.ReadAllText(map1Path);
            var (map1, _) = MapLoader.LoadFromJson(json1);

            var allStations = map1.Stations.Select(s => new RcsStationDto
            {
                Id = s.Id,
                Name = s.Name,
                Type = s.Type.ToString(),
                X = s.Position.X,
                Y = s.Position.Y
            }).ToList();

            var pickCandidates = allStations.Where(s => s.Type == "Pick").ToList();
            Assert.AreEqual(2, pickCandidates.Count);

            var mockGrpc = new MockGrpcRobotMonitorClient();
            var service = new ContinuousDispatchService(null, new MockRcsTaskClient(), null, mockGrpc);

            // 即使一侧小车多、另一侧小车少 (如右侧 5 台，左侧 1 台)，由于 WarehouseMap1 是独立单区块对单上货口，直接持续均匀派发
            mockGrpc.Robots = new List<WesRobotMonitoringDto>
            {
                new WesRobotMonitoringDto { Id = 1, GridX = 11, GridY = 22, LinearSpeed = 0f, HasCargo = false },
                new WesRobotMonitoringDto { Id = 2, GridX = 25, GridY = 22, LinearSpeed = 0f, HasCargo = false },
                new WesRobotMonitoringDto { Id = 3, GridX = 24, GridY = 22, LinearSpeed = 0f, HasCargo = false },
                new WesRobotMonitoringDto { Id = 4, GridX = 23, GridY = 22, LinearSpeed = 0f, HasCargo = false },
                new WesRobotMonitoringDto { Id = 5, GridX = 22, GridY = 22, LinearSpeed = 0f, HasCargo = false },
                new WesRobotMonitoringDto { Id = 6, GridX = 21, GridY = 22, LinearSpeed = 0f, HasCargo = false }
            };

            int pick205Count = 0;
            int pick206Count = 0;
            for (int i = 0; i < 20; i++)
            {
                var chosen = await service.SelectPickStationAsync(allStations, pickCandidates, new Random(i), CancellationToken.None);
                if (chosen.Id == 205) pick205Count++;
                else if (chosen.Id == 206) pick206Count++;
            }

            Assert.AreEqual(10, pick205Count, "独立 1 对 1 上货口拓扑下，上货口 205 必须持续均匀接单，绝不发生单侧饿死");
            Assert.AreEqual(10, pick206Count, "独立 1 对 1 上货口拓扑下，上货口 206 必须持续均匀接单");
        }

        [TestMethod]
        public async Task ContinuousDispatchService_SelectPickStation_MultiBlockPick_PrefersMostWaitingRobots()
        {
            // 构造拓扑：上货口-1 空间邻接 2 个独立等待区块 (A 区 X: 2..5, Y: 10; B 区 X: 7..10, Y: 10; 上货口-1 位于 (6, 10))
            // 上货口-2 空间邻接 1 个独立等待区块 (C 区 X: 15..18, Y: 10; 上货口-2 位于 (19, 10))
            var pick1 = new RcsStationDto { Id = 1, Name = "上货口-1", Type = "Pick", X = 6, Y = 10 };
            var pick2 = new RcsStationDto { Id = 2, Name = "上货口-2", Type = "Pick", X = 19, Y = 10 };

            var allStations = new List<RcsStationDto> { pick1, pick2 };
            for (int x = 2; x <= 5; x++) allStations.Add(new RcsStationDto { Id = 10 + x, Name = $"等待位-A-{x}", Type = "Waiting", X = x, Y = 10 });
            for (int x = 7; x <= 10; x++) allStations.Add(new RcsStationDto { Id = 20 + x, Name = $"等待位-B-{x}", Type = "Waiting", X = x, Y = 10 });
            for (int x = 15; x <= 18; x++) allStations.Add(new RcsStationDto { Id = 30 + x, Name = $"等待位-C-{x}", Type = "Waiting", X = x, Y = 10 });

            var pickCandidates = new List<RcsStationDto> { pick1, pick2 };

            var mockGrpc = new MockGrpcRobotMonitorClient();
            var service = new ContinuousDispatchService(null, new MockRcsTaskClient(), null, mockGrpc);

            // 当上货口-1 的多个区块内停靠了较多小车时 (4 台停在 A/B 区)，而上货口-2 仅 1 台停在 C 区
            mockGrpc.Robots = new List<WesRobotMonitoringDto>
            {
                new WesRobotMonitoringDto { Id = 1, GridX = 5, GridY = 10, LinearSpeed = 0f, HasCargo = false },
                new WesRobotMonitoringDto { Id = 2, GridX = 4, GridY = 10, LinearSpeed = 0f, HasCargo = false },
                new WesRobotMonitoringDto { Id = 3, GridX = 7, GridY = 10, LinearSpeed = 0f, HasCargo = false },
                new WesRobotMonitoringDto { Id = 4, GridX = 8, GridY = 10, LinearSpeed = 0f, HasCargo = false },
                new WesRobotMonitoringDto { Id = 5, GridX = 18, GridY = 10, LinearSpeed = 0f, HasCargo = false }
            };

            var selected = await service.SelectPickStationAsync(allStations, pickCandidates, new Random(42), CancellationToken.None);
            Assert.IsNotNull(selected);
            Assert.AreEqual(1, selected.Id, "当存在连接多个等待区块的上货口且积压较多车辆时，应优先向其发单泄洪");
        }

        [TestMethod]
        public void TaskManager_Idempotency_SameTask_ReturnsExistingWithoutDuplication()
        {
            var manager = new TaskManager();
            var pick = new Station(1, "Pick-1", StationType.Pick, new GridPoint(1, 1));
            var drop = new Station(2, "Drop-1", StationType.Drop, new GridPoint(5, 5));

            string taskId = "TASK-001";

            // 第一次创建
            bool created1 = manager.TryCreateOrGetTask(pick, drop, taskId, 1, out var task1, out string conflict1);
            Assert.IsTrue(created1);
            Assert.IsNull(conflict1);
            Assert.AreEqual(taskId, task1.ExternalTaskId);
            Assert.AreEqual(1, manager.Tasks.Count);

            // 第二次使用相同内容提交同一个 TaskId（幂等）
            bool created2 = manager.TryCreateOrGetTask(pick, drop, taskId, 1, out var task2, out string conflict2);
            Assert.IsTrue(created2);
            Assert.IsNull(conflict2);
            Assert.AreSame(task1, task2);
            Assert.AreEqual(1, manager.Tasks.Count, "同 ID 同内容重复提交不得在队列中创建新任务");
        }

        [TestMethod]
        public void TaskManager_Idempotency_DifferentContent_ReturnsConflict()
        {
            var manager = new TaskManager();
            var pick1 = new Station(1, "Pick-1", StationType.Pick, new GridPoint(1, 1));
            var drop1 = new Station(2, "Drop-1", StationType.Drop, new GridPoint(5, 5));
            var drop2 = new Station(3, "Drop-2", StationType.Drop, new GridPoint(6, 6));

            string taskId = "TASK-002";

            // 第一次提交
            bool ok1 = manager.TryCreateOrGetTask(pick1, drop1, taskId, 1, out var task1, out string conflict1);
            Assert.IsTrue(ok1);
            Assert.IsNull(conflict1);

            // 第二次提交相同 TaskId，但目的地改为 drop2（冲突）
            bool ok2 = manager.TryCreateOrGetTask(pick1, drop2, taskId, 1, out var task2, out string conflict2);
            Assert.IsFalse(ok2, "同 ID 不同内容必须返回冲突");
            Assert.IsNotNull(conflict2);
            StringAssert.Contains(conflict2, "不匹配");
            Assert.AreSame(task1, task2);
            Assert.AreEqual(1, manager.Tasks.Count);
        }

        [TestMethod]
        public void SimulationApp_HandleExternalCreateTask_SupportsNameAndIdMatching()
        {
            var app = new SimulationApp();

            // 0. 模式限制验证：在非分拣模式 (如 SingleRobot) 下必须拒绝派发
            app.CurrentMode = SimulationMode.SingleRobot;
            var rejectRes = app.HandleExternalCreateTask("上货区", "卸货区-1", "TASK-REJECT-1");
            Assert.IsFalse(rejectRes.Success);
            StringAssert.Contains(rejectRes.ErrorMessage, "分拣模式");

            // 切换为分拣模式
            app.CurrentMode = SimulationMode.Sorting;

            // 1. 按名称匹配（"上货区" -> "卸货区-1"）
            var res1 = app.HandleExternalCreateTask("上货区", "卸货区-1", "TASK-NAME-1");
            Assert.IsTrue(res1.Success, res1.ErrorMessage);
            Assert.IsNotNull(res1.Task);
            Assert.AreEqual("上货区", res1.Task.Source);
            Assert.AreEqual("卸货区-1", res1.Task.Destination);

            // 2. 按数字 ID 匹配（"1" -> "2"）
            var res2 = app.HandleExternalCreateTask("1", "2", "TASK-ID-2");
            Assert.IsTrue(res2.Success, res2.ErrorMessage);
            Assert.IsNotNull(res2.Task);
            Assert.AreEqual("上货区", res2.Task.Source);
            Assert.AreEqual("卸货区-1", res2.Task.Destination);

            // 3. 错误站点名称
            var res3 = app.HandleExternalCreateTask("不存在的站点", "卸货区-1", "TASK-ERR-3");
            Assert.IsFalse(res3.Success);
            StringAssert.Contains(res3.ErrorMessage, "未找到");

            // 4. 起终点相同
            var res4 = app.HandleExternalCreateTask("上货区", "上货区", "TASK-ERR-4");
            Assert.IsFalse(res4.Success);
            StringAssert.Contains(res4.ErrorMessage, "不能相同");
        }

        [TestMethod]
        public async Task WesTaskService_CreateTask_WithIdempotencyAndValidation()
        {
            var repo = new InMemoryWesTaskRepository();
            var mockClient = new MockRcsTaskClient();
            var service = new WesTaskService(repo, mockClient);

            // 1. 成功创建任务
            var req1 = new CreateTaskRequest { Source = "上货区", Destination = "卸货区-1", TaskId = "WES-101" };
            var result1 = await service.CreateTaskAsync(req1);
            Assert.IsTrue(result1.Success);
            Assert.AreEqual("WES-101", result1.Task.TaskId);
            Assert.AreEqual(WesTaskStatus.Pending, result1.Task.Status);

            // 2. 幂等重复创建
            var result2 = await service.CreateTaskAsync(req1);
            Assert.IsTrue(result2.Success);
            Assert.AreEqual("WES-101", result2.Task.TaskId);
            Assert.AreEqual(1, repo.GetAll().Count);

            // 3. 冲突创建（同 ID 不同终点）
            var reqConflict = new CreateTaskRequest { Source = "上货区", Destination = "卸货区-2", TaskId = "WES-101" };
            var resultConflict = await service.CreateTaskAsync(reqConflict);
            Assert.IsFalse(resultConflict.Success);
            Assert.IsTrue(resultConflict.IsConflict);

            // 4. 起终点相同校验
            var reqSame = new CreateTaskRequest { Source = "上货区", Destination = "上货区" };
            var resultSame = await service.CreateTaskAsync(reqSame);
            Assert.IsFalse(resultSame.Success);
            StringAssert.Contains(resultSame.ErrorMessage, "不能相同");
        }

        [TestMethod]
        public void WesTaskService_ClearCompletedTasks_RemovesOnlyTerminalTasks()
        {
            var repo = new InMemoryWesTaskRepository();
            var mockClient = new MockRcsTaskClient();
            var service = new WesTaskService(repo, mockClient);

            var t1 = new WesTask("TASK-PENDING", "上货区", "卸货区-1") { Status = WesTaskStatus.Pending };
            var t2 = new WesTask("TASK-RUNNING", "上货区", "卸货区-2") { Status = WesTaskStatus.Running };
            var t3 = new WesTask("TASK-COMPLETED", "上货区", "卸货区-3") { Status = WesTaskStatus.Completed };
            var t4 = new WesTask("TASK-FAILED", "上货区", "卸货区-4") { Status = WesTaskStatus.Failed };

            repo.TryAdd(t1);
            repo.TryAdd(t2);
            repo.TryAdd(t3);
            repo.TryAdd(t4);

            Assert.AreEqual(4, service.GetAllTasks().Count);

            int cleared = service.ClearCompletedTasks();
            Assert.AreEqual(2, cleared);

            var remaining = service.GetAllTasks();
            Assert.AreEqual(2, remaining.Count);
            Assert.IsTrue(remaining.Any(t => t.TaskId == "TASK-PENDING"));
            Assert.IsTrue(remaining.Any(t => t.TaskId == "TASK-RUNNING"));
            Assert.IsFalse(remaining.Any(t => t.TaskId == "TASK-COMPLETED"));
            Assert.IsFalse(remaining.Any(t => t.TaskId == "TASK-FAILED"));
        }

        [TestMethod]
        public void SimulationApp_WhenMapReloaded_GetCurrentStationsReflectsNewMap()
        {
            var app = new SimulationApp();
            var initialStations = app.GetCurrentStations();
            Assert.IsTrue(initialStations.Count > 0);

            // 加载包含新站点名称与坐标的自定义地图
            string customMapJson = @"{
                ""Name"": ""CustomMiniMap"",
                ""Width"": 10,
                ""Height"": 10,
                ""CellSizeMeters"": 0.55,
                ""Obstacles"": [],
                ""Stations"": [
                    { ""Id"": 101, ""Name"": ""定制上货位"", ""Type"": ""Pick"", ""X"": 1, ""Y"": 1 },
                    { ""Id"": 102, ""Name"": ""定制卸货位"", ""Type"": ""Drop"", ""X"": 8, ""Y"": 8 }
                ],
                ""InitialRobots"": [
                    { ""Id"": 1, ""X"": 1, ""Y"": 1, ""Orientation"": ""Right"" }
                ]
            }";

            app.LoadMapFromJson(customMapJson);
            var reloadedStations = app.GetCurrentStations();
            Assert.AreEqual(2, reloadedStations.Count);
            Assert.AreEqual("定制上货位", reloadedStations[0].Name);
            Assert.AreEqual("定制卸货位", reloadedStations[1].Name);

            // 验证针对新地图站点的下发成功 (分拣模式下)
            app.CurrentMode = SimulationMode.Sorting;
            var result = app.HandleExternalCreateTask("定制上货位", "定制卸货位", "MAP-RELOAD-001");
            Assert.IsTrue(result.Success, result.ErrorMessage);
            Assert.AreEqual("定制上货位", result.Task.Source);
            Assert.AreEqual("定制卸货位", result.Task.Destination);
        }

        private class NetworkFailingRcsClient : IRcsTaskClient
        {
            public Task<RcsTaskDispatchResult> DispatchTaskAsync(RcsTaskDispatchRequest request, CancellationToken cancellationToken = default)
            {
                return Task.FromResult(RcsTaskDispatchResult.Failure("网络连接超时", isNetworkError: true));
            }

            public Task<RcsTaskQueryResult> QueryTaskStatusAsync(string taskId, CancellationToken cancellationToken = default)
            {
                return Task.FromResult(RcsTaskQueryResult.NetworkError(taskId, "连接已断开"));
            }

            public Task<System.Collections.Generic.IReadOnlyList<RcsStationDto>> GetStationsAsync(CancellationToken cancellationToken = default)
            {
                return Task.FromResult<System.Collections.Generic.IReadOnlyList<RcsStationDto>>(Array.Empty<RcsStationDto>());
            }

            public Task<WarehouseGridSimulation.Wes.Services.Grpc.WesRobotListResponseDto> GetRobotStatusListAsync(CancellationToken cancellationToken = default)
            {
                return Task.FromResult(new WarehouseGridSimulation.Wes.Services.Grpc.WesRobotListResponseDto
                {
                    Success = false,
                    ErrorMessage = "网络连接超时",
                    Robots = Array.Empty<WarehouseGridSimulation.Wes.Services.Grpc.WesRobotMonitoringDto>()
                });
            }
        }

        [TestMethod]
        public async Task WesTaskService_NetworkError_PreservesTaskAndDoesNotMarkFailed()
        {
            var repo = new InMemoryWesTaskRepository();
            var failingClient = new NetworkFailingRcsClient();
            var service = new WesTaskService(repo, failingClient);

            var req = new CreateTaskRequest { Source = "上货区", Destination = "卸货区-1", TaskId = "WES-NET-01" };
            var result = await service.CreateTaskAsync(req);

            Assert.IsTrue(result.Success, "即使下发遭遇网络异常，本地任务也应当保存待确认");
            var saved = repo.GetById("WES-NET-01");
            Assert.IsNotNull(saved);
            Assert.AreEqual(WesTaskStatus.Pending, saved.Status, "网络异常不得盲目判定任务失败");
            StringAssert.Contains(saved.ErrorMessage, "网络原因");
        }

        [TestMethod]
        public async Task TaskStatusPollingService_UpdatesStatus_AndIgnoresNetworkFailures()
        {
            var repo = new InMemoryWesTaskRepository();
            var mockClient = new MockRcsTaskClient();
            var pollingService = new TaskStatusPollingService(repo, mockClient, null, null);

            // 初始任务，状态为 Pending
            var task = new WesTask("POLL-01", "上货区", "卸货区-1");
            repo.TryAdd(task);
            await mockClient.DispatchTaskAsync(new RcsTaskDispatchRequest { TaskId = "POLL-01", Source = "上货区", Destination = "卸货区-1" });

            // 第一次轮询：由于刚创建不久，状态仍为 Pending
            await pollingService.PollActiveTasksAsync(CancellationToken.None);
            Assert.AreEqual(WesTaskStatus.Pending, repo.GetById("POLL-01").Status);

            // 切换为网络故障客户端进行轮询
            var networkFailingPollingService = new TaskStatusPollingService(repo, new NetworkFailingRcsClient(), null, null);
            await networkFailingPollingService.PollActiveTasksAsync(CancellationToken.None);
            Assert.AreEqual(WesTaskStatus.Pending, repo.GetById("POLL-01").Status, "查询网络失败时保持原状态");
        }

        [TestMethod]
        public async Task RcsHttpServer_EndToEnd_DispatchQueryAndComplete()
        {
            // 端到端集成测试：启动真实 RcsHttpServer，通过 HttpClient 发起 POST 与 GET 请求，并单步驱动仿真完成
            var map = new GridMap(10, 10, 0.55f);
            var pick = new Station(1, "Pick-1", StationType.Pick, new GridPoint(2, 2));
            var drop = new Station(2, "Drop-1", StationType.Drop, new GridPoint(4, 2));
            map.AddStation(pick);
            map.AddStation(drop);

            var engine = new SimulationEngine(map, new SimulationConfig { FixedDeltaTime = 0.1f, EnableBackgroundWorker = false });
            var robot = new SimulatedRobot(1, new GridPoint(1, 2), 0f, 0.55f);
            engine.AddRobot(robot);

            var app = new SimulationApp();
            app.SetBackgroundWorkerEnabled(false);
            // 将默认地图与单车加载入仿真
            int port = 5923; // 使用专有测试端口避免冲突
            using var server = new RcsHttpServer(app, port);
            await server.StartAsync();

            using var http = new HttpClient { BaseAddress = new Uri($"http://localhost:{port}/") };

            try
            {
                // 0. 验证获取当前地图全部站点接口 GET /api/v1/stations
                using var stationsRes = await http.GetAsync("api/v1/stations");
                Assert.AreEqual(HttpStatusCode.OK, stationsRes.StatusCode);
                var stationsList = await stationsRes.Content.ReadFromJsonAsync<JsonElement>();
                Assert.IsTrue(stationsList.GetArrayLength() > 0, "当前地图必须包含有效站点");

                // 1. 模式拦截测试：在 SingleRobot 模式下发起 HTTP 下发必须被拒绝
                app.CurrentMode = SimulationMode.SingleRobot;
                var postPayload = new
                {
                    taskId = "E2E-TASK-001",
                    taskType = "Move",
                    source = "上货区",
                    destination = "卸货区-1"
                };
                using var rejectRes = await http.PostAsJsonAsync("api/v1/tasks", postPayload);
                Assert.AreEqual(HttpStatusCode.BadRequest, rejectRes.StatusCode);
                var rejectJson = await rejectRes.Content.ReadFromJsonAsync<JsonElement>();
                StringAssert.Contains(rejectJson.GetProperty("error").GetString(), "分拣模式");

                // 2. 切换为分拣模式后发起 HTTP 任务下发 POST /api/v1/tasks
                app.CurrentMode = SimulationMode.Sorting;
                using var postRes = await http.PostAsJsonAsync("api/v1/tasks", postPayload);
                Assert.AreEqual(HttpStatusCode.OK, postRes.StatusCode);
                var postBody = await postRes.Content.ReadFromJsonAsync<JsonElement>();
                Assert.AreEqual("E2E-TASK-001", postBody.GetProperty("taskId").GetString());
                Assert.AreEqual("Pending", postBody.GetProperty("status").GetString());

                // 3. 幂等验证：同 ID、同内容再发一次
                using var postDupRes = await http.PostAsJsonAsync("api/v1/tasks", postPayload);
                Assert.AreEqual(HttpStatusCode.OK, postDupRes.StatusCode);

                // 4. 冲突验证：同 ID、不同终点
                var conflictPayload = new
                {
                    taskId = "E2E-TASK-001",
                    taskType = "Move",
                    source = "上货区",
                    destination = "卸货区-2"
                };
                using var postConflictRes = await http.PostAsJsonAsync("api/v1/tasks", conflictPayload);
                Assert.AreEqual(HttpStatusCode.Conflict, postConflictRes.StatusCode);

                // 5. HTTP 状态查询 GET /api/v1/tasks/{taskId}
                using var getRes = await http.GetAsync("api/v1/tasks/E2E-TASK-001");
                Assert.AreEqual(HttpStatusCode.OK, getRes.StatusCode);
                var getBody = await getRes.Content.ReadFromJsonAsync<JsonElement>();
                Assert.AreEqual("E2E-TASK-001", getBody.GetProperty("taskId").GetString());
                Assert.AreEqual("Pending", getBody.GetProperty("status").GetString());

                // 6. 验证任务在分拣任务池中成功建立
                var rcsTaskInfo = app.GetExternalTaskInfo("E2E-TASK-001");
                Assert.IsNotNull(rcsTaskInfo);
                Assert.AreEqual("E2E-TASK-001", rcsTaskInfo.TaskId);
                Assert.AreEqual("上货区", rcsTaskInfo.Source);
                Assert.AreEqual("卸货区-1", rcsTaskInfo.Destination);

                // 7. 统一 HTTP 监控端点查询 GET /api/v1/robots
                var rcsClient = new HttpRcsTaskClient(http);
                var robotListDto = await rcsClient.GetRobotStatusListAsync();
                Assert.IsTrue(robotListDto.Success);
                Assert.AreEqual("Sorting", robotListDto.ActiveMode);
                Assert.AreEqual(app.Robots.Count, robotListDto.TotalCount);
                Assert.IsTrue(robotListDto.Robots.Count > 0);
                Assert.AreEqual(1, robotListDto.Robots[0].Id);
                Assert.AreEqual(robotListDto.Robots.Count(r => !r.IsInWaitingZone), robotListDto.OnlineRobotsCount, "在线活跃车数必须等于不在等待区的小车数量");
            }
            finally
            {
                await server.StopAsync();
            }
        }

        [TestMethod]
        public void ContinuousDispatchService_CanStartAndStop()
        {
            var mockRcs = new MockRcsTaskClient();
            var service = new ContinuousDispatchService(null, mockRcs, null);

            Assert.IsFalse(service.IsRunning);
            Assert.AreEqual(0, service.DispatchedCount);

            bool started = service.Start(2.5);
            Assert.IsTrue(started);
            Assert.IsTrue(service.IsRunning);
            Assert.AreEqual(2.5, service.IntervalSeconds);

            var status = service.GetStatus();
            Assert.IsTrue(status.IsRunning);
            Assert.AreEqual(2.5, status.IntervalSeconds);

            service.Stop();
            Assert.IsFalse(service.IsRunning);
        }

        private sealed class LocalSingleRobotView : WarehouseGridSimulation.Skia.UI.Presentation.ISingleRobotView
        {
            public void ShowStatus(WarehouseGridSimulation.Skia.UI.Presentation.UiStatus status) { }
            public void SetNavigationControlsEnabled(bool startNavigationEnabled, bool algorithmSelectionEnabled) { }
        }

        private sealed class LocalTestView : WarehouseGridSimulation.Skia.UI.Presentation.IMultiRobotView
        {
            public void ShowStatus(WarehouseGridSimulation.Skia.UI.Presentation.UiStatus status) { }
        }

        [TestMethod]
        public void SimulationUiController_WhenReloadingMap_PreservesCurrentMode()
        {
            // 验证无论在单机、多机调度还是分拣模式下，更换地图后模式保持不变。
            var app = new SimulationApp();
            app.SetBackgroundWorkerEnabled(false);
            var singleView = new LocalSingleRobotView();
            var multiView = new LocalTestView();
            var notifications = new LocalTestNotifications();
            using var controller = new WarehouseGridSimulation.Skia.UI.SimulationUiController(app, singleView, multiView, notifications);

            string customMapJson = @"{
                ""Name"": ""CustomMiniMap"",
                ""Width"": 15,
                ""Height"": 15,
                ""CellSizeMeters"": 0.55,
                ""Obstacles"": [],
                ""Stations"": [
                    { ""Id"": 1, ""Name"": ""上货区"", ""Type"": ""Pick"", ""X"": 5, ""Y"": 13 },
                    { ""Id"": 2, ""Name"": ""卸货区-1"", ""Type"": ""Drop"", ""X"": 2, ""Y"": 2 },
                    { ""Id"": 3, ""Name"": ""等待位-1"", ""Type"": ""Waiting"", ""X"": 4, ""Y"": 13 },
                    { ""Id"": 4, ""Name"": ""等待位-2"", ""Type"": ""Waiting"", ""X"": 3, ""Y"": 13 }
                ],
                ""InitialRobots"": [
                    { ""Id"": 1, ""X"": 4, ""Y"": 13, ""Orientation"": ""Right"" }
                ]
            }";

            // 1. 验证单机模式更换地图后依然保持单机模式
            controller.SelectMode(SimulationMode.SingleRobot, 1);
            Assert.AreEqual(SimulationMode.SingleRobot, controller.CurrentMode);
            controller.LoadMapFromJson(customMapJson, 1);
            Assert.AreEqual(SimulationMode.SingleRobot, controller.CurrentMode, "单机模式更换地图后必须依然保持单机模式");

            // 2. 验证多机调度模式更换地图后依然保持多机模式
            controller.SelectMode(SimulationMode.MultiRobot, 4);
            Assert.AreEqual(SimulationMode.MultiRobot, controller.CurrentMode);
            controller.LoadMapFromJson(customMapJson, 4);
            Assert.AreEqual(SimulationMode.MultiRobot, controller.CurrentMode, "多机调度模式更换地图后必须依然保持多机模式");
            Assert.AreEqual(4, app.Robots.Count, "多机模式更换地图后应重新生成指定数量的机群");

            // 3. 验证分拣模式更换地图后依然保持分拣模式
            controller.SelectMode(SimulationMode.Sorting, 2);
            Assert.AreEqual(SimulationMode.Sorting, controller.CurrentMode);
            controller.LoadMapFromJson(customMapJson, 2);
            Assert.AreEqual(SimulationMode.Sorting, controller.CurrentMode, "分拣模式更换地图后必须依然保持分拣模式");
            Assert.AreEqual(2, app.Robots.Count, "分拣模式更换地图后应在新地图等待区部署指定数量的小车");
        }

        private sealed class LocalTestNotifications : WarehouseGridSimulation.Skia.UI.Presentation.IUserNotificationSink
        {
            public void Show(WarehouseGridSimulation.Skia.UI.Presentation.UiNotification notification) { }
        }

        [TestMethod]
        public void DiagnoseSortingTaskDispatchLoop()
        {
            var app = new SimulationApp();
            app.SetBackgroundWorkerEnabled(false);
            app.CurrentMode = SimulationMode.Sorting;
            var view = new LocalTestView();
            using var presenter = new WarehouseGridSimulation.Skia.UI.MultiRobotPresenter(app, view, new LocalTestNotifications()) { Mode = SimulationMode.Sorting };

            presenter.GenerateRandomRobots(5);
            presenter.HandleStartSortingNavigation(MultiAgentPlannerRegistry.Default, new MultiAgentPlanOptions());

            var initialSnapshots = app.SortingTaskManager.GetSnapshots();
            Console.WriteLine($"INITIAL_TASKS_COUNT: {initialSnapshots.Count}");
            foreach (var t in initialSnapshots)
            {
                Console.WriteLine($"  Task #{t.TaskId}: {t.CargoCode}, Status={t.Status}");
            }

            app.HandleExternalCreateTask("上货区", "卸货区-1", "WES-SINGLE-001");

            var afterWesSnapshots = app.SortingTaskManager.GetSnapshots();
            Console.WriteLine($"AFTER_WES_TASKS_COUNT: {afterWesSnapshots.Count}");

            for (int tick = 0; tick < 200; tick++)
            {
                app.Step();
                presenter.UpdateTickState();
            }

            var finalSnapshots = app.SortingTaskManager.GetSnapshots();
            Console.WriteLine($"FINAL_TASKS_COUNT: {finalSnapshots.Count}");
            foreach (var t in finalSnapshots)
            {
                Console.WriteLine($"  Task #{t.TaskId}: {t.CargoCode}, Status={t.Status}, Robot={t.AssignedRobotId}");
            }
        }
    }
}
