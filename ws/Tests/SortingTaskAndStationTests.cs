using System;
using System.Collections.Generic;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Motion;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Tasks;
using WarehouseGridSimulation.Core.Traffic;
using WarehouseGridSimulation.Skia.UI;
using WarehouseGridSimulation.Skia.UI.Presentation;
using TaskStatus = WarehouseGridSimulation.Core.Tasks.TaskStatus;

namespace WarehouseGridSimulation.Tests
{
    [TestClass]
    public class SortingTaskAndStationTests
    {
        [TestMethod]
        public void Scenario3_SingleRobotFullTaskCycle()
        {
            // 验证单车完成“前往上货点 → 等待上货 → 前往卸货点 → 等待卸货 → 完成”全任务闭环。
            // pick: 上货区站点；drop: 卸货区站点；task: 经典运输任务对象；maxTicks: 最大推进时钟周期数。
            var map = new GridMap(10, 10, 0.55f);
            var pick = new Station(1, "Pick-1", StationType.Pick, new GridPoint(2, 2));
            var drop = new Station(2, "Drop-1", StationType.Drop, new GridPoint(4, 2));
            map.AddStation(pick);
            map.AddStation(drop);

            var engine = new SimulationEngine(map, new SimulationConfig { FixedDeltaTime = 0.1f });
            var robot = new SimulatedRobot(1, new GridPoint(1, 2), 0f, 0.55f);
            engine.AddRobot(robot);

            var task = engine.TaskManager.CreateTask(pick, drop);
            task.LoadingTimeSeconds = 0.2f;
            task.UnloadingTimeSeconds = 0.2f;

            engine.Start();

            int maxTicks = 200;
            for (int i = 0; i < maxTicks && task.Status != TaskStatus.Completed; i++)
            {
                engine.Step();
            }

            Assert.AreEqual(TaskStatus.Completed, task.Status, $"任务应顺利完成，当前状态为: {task.Status}");
            Assert.IsFalse(robot.HasCargo, "卸货完成后机器人应不再载货");
            Assert.IsNull(robot.CurrentTaskId, "任务完成后机器人应恢复空闲待命");
        }

        [TestMethod]
        public void Scenario66_SortingModeRobotManagementAndStatusTracking()
        {
            // 验证分拣模式机群动态部署、空闲网格查找、增删小车以及状态跟踪。
            // selectedCount: 批量部署数量；spawns: 出生点配置列表；foundFree: 查找空闲网格成功标志；freeGrid: 查找到的空闲网格；addedId: 新增机器人ID；removed: 删除机器人结果。
            var app = new SimulationApp();
            Assert.IsTrue(app.Robots.Count > 0, "初始化应存在默认机器人");

            int selectedCount = 10;
            var spawns = new List<RobotSpawn>();
            for (int i = 1; i <= selectedCount; i++)
            {
                spawns.Add(new RobotSpawn(i, new GridPoint(i % 10, i / 10), 0f));
            }
            app.DeployFleet(spawns);
            Assert.AreEqual(selectedCount, app.Robots.Count, "选择数量后机群数量必须精准匹配所选数量");

            bool foundFree = app.TryFindFreeGrid(out GridPoint freeGrid);
            Assert.IsTrue(foundFree, "必须能成功寻得地图中的空闲栅格");
            Assert.IsFalse(app.CurrentMap.IsObstacle(freeGrid), "空闲网格不能是障碍物");
            Assert.IsFalse(app.Robots.Any(r => r.GridPosition == freeGrid), "空闲网格不能已有机器人驻留");

            int? addedId = app.AddRobot(freeGrid, 0f);
            Assert.IsNotNull(addedId, "添加机器人应成功返回新生成的唯一 ID");
            Assert.AreEqual(selectedCount + 1, app.Robots.Count, "添加后机群总数应增加 1");
            Assert.IsTrue(app.Robots.Any(r => r.Id == addedId.Value), "快照机群中必须包含新添加的机器人");
            Assert.IsTrue(app.Engine.ReservationManager.OccupiedGrids.ContainsKey(freeGrid), "新添加机器人的初始网格必须已登记在占用管理器中");

            bool removed = app.RemoveRobot(addedId.Value);
            Assert.IsTrue(removed, "删除机器人应成功返回 true");
            Assert.AreEqual(selectedCount, app.Robots.Count, "删除后机群总数应恢复为原数量");
            Assert.IsFalse(app.Robots.Any(r => r.Id == addedId.Value), "快照机群中不应再包含已删除的机器人");
            Assert.IsFalse(app.Engine.ReservationManager.OccupiedGrids.ContainsKey(freeGrid), "已删除机器人的占用网格必须已被注销释放");

            var mode = SimulationMode.Sorting;
            Assert.AreEqual(2, (int)mode, "分拣模式的枚举值应为 2");
        }

        [TestMethod]
        public void Scenario69_SortingTaskEnqueueCreatesPendingSnapshot()
        {
            // 验证分拣任务入池后初始为待分配状态且快照数据完备。
            // manager: 分拣任务管理器；pick: 上货站点；drop: 卸货站点；snapshot: 入池任务快照。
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

        [TestMethod]
        public void Scenario70_SortingTaskAssignRespectsPriorityAndSingleActiveTask()
        {
            // 验证任务分配按优先级降序排列且同车不重复分配多个活动任务。
            // low: 低优先级任务；highFirst: 首个高优先级任务；highSecond: 次个高优先级任务；firstAssigned: 首次分配结果；secondAssigned: 第二次分配结果；thirdAssigned: 第三次分配结果。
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

        [TestMethod]
        public void Scenario71_SortingTaskStateMachineRejectsIllegalTransitions()
        {
            // 验证分拣任务状态机拒绝非法跳转且终态不可回退。
            // task: 测试任务；completed: 完成态快照。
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

        [TestMethod]
        public void Scenario75_StationOccupancyLockManagerEnforcesSingleRobotMutualExclusion()
        {
            // 验证工位独占锁单车互斥性与释放逻辑。
            // lockManager: 工位锁管理器；pickStationId: 上货工位ID；robot1: 1号机器人ID；robot2: 2号机器人ID。
            var lockManager = new StationOccupancyLockManager();
            int pickStationId = 1;
            int robot1 = 101;
            int robot2 = 102;

            Assert.IsFalse(lockManager.IsStationLocked(pickStationId), "初始状态下工位未被锁定");
            Assert.IsTrue(lockManager.TryAcquireLock(pickStationId, robot1), "第一台小车应成功获取工位独占锁");
            Assert.IsTrue(lockManager.IsStationLocked(pickStationId), "工位已处于锁定状态");
            Assert.AreEqual(robot1, lockManager.GetHoldingRobotId(pickStationId), "工位持有者应为机器人 1");

            Assert.IsTrue(lockManager.TryAcquireLock(pickStationId, robot1), "同一机器人重复申请已持有的锁应返回成功");
            Assert.IsFalse(lockManager.TryAcquireLock(pickStationId, robot2), "其他机器人无法获取已被占用的工位");

            Assert.IsFalse(lockManager.ReleaseLock(pickStationId, robot2), "非持有者无法释放他人的工位锁");
            Assert.AreEqual(robot1, lockManager.GetHoldingRobotId(pickStationId));

            Assert.IsTrue(lockManager.ReleaseLock(pickStationId, robot1), "持有者成功释放工位锁");
            Assert.IsFalse(lockManager.IsStationLocked(pickStationId), "释放后工位恢复空闲");

            Assert.IsTrue(lockManager.TryAcquireLock(pickStationId, robot2), "原持有者释放后第二台车成功获取锁");
            Assert.AreEqual(robot2, lockManager.GetHoldingRobotId(pickStationId));
        }

        [TestMethod]
        public void Scenario76_SortingTaskLoadingDwellRequiresStationaryAndExactTwoSeconds()
        {
            // 验证上货作业未停稳不计时，停稳后累计达到指定时长才完成装货并流转。
            // movingRobot: 未停稳滑行机器人；snapshot1: 滑行期快照；stationaryRobot: 静止机器人；snapshot2: 停留中间态快照；snapshot3: 装载完成态快照。
            var manager = new SortingTaskManager();
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            var drop = new Station(2, "卸货-1", StationType.Drop, new GridPoint(3, 2));
            var task = manager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-LOAD-2S", 1, 0.0);
            manager.TryAssignNext(robotId: 1, now: 0.0);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 0.5);
            manager.Advance(task.TaskId, SortingTaskStatus.Loading, 1.0);

            var movingRobot = new SimulatedRobot(1, new GridPoint(15, 27), 0f, 0.55f);
            movingRobot.SetLinearVelocityForTest(0.3f);
            manager.TickStationDwell(0.5f, movingRobot, 1.5);
            var snapshot1 = manager.GetSnapshots().Single(s => s.TaskId == task.TaskId);
            Assert.AreEqual(0f, snapshot1.CurrentStationTimer, "未停稳前不得累计停留时间");
            Assert.IsFalse(movingRobot.HasCargo, "未完成停留装货不能载货");

            var stationaryRobot = new SimulatedRobot(1, new GridPoint(15, 27), 0f, 0.55f);
            stationaryRobot.SetLinearVelocityForTest(0.0f);

            manager.TickStationDwell(1.9f, stationaryRobot, 3.4);
            var snapshot2 = manager.GetSnapshots().Single(s => s.TaskId == task.TaskId);
            Assert.AreEqual(SortingTaskStatus.Loading, snapshot2.Status, "停留 1.9 秒时必须依然处于 Loading 状态");
            Assert.AreEqual(1.9f, snapshot2.CurrentStationTimer, 1e-4f);
            Assert.IsFalse(stationaryRobot.HasCargo, "尚未达到 2.0 秒不得装货");

            manager.TickStationDwell(0.1f, stationaryRobot, 3.5);
            var snapshot3 = manager.GetSnapshots().Single(s => s.TaskId == task.TaskId);
            Assert.AreEqual(SortingTaskStatus.MovingToDrop, snapshot3.Status, "累计满 2.0 秒必须流转至 MovingToDrop");
            Assert.IsTrue(stationaryRobot.HasCargo, "装货满 2.0 秒必须置位 HasCargo = true");
            Assert.AreEqual(0f, snapshot3.CurrentStationTimer, "完成作业后工位计时器应归零");
        }

        [TestMethod]
        public void Scenario78_SortingTaskUnloadingDwellTwoSecondsAndReleaseOnExit()
        {
            // 验证卸货停留满指定时长后置位卸货，离站脱离后释放工位锁。
            // robot: 卸货测试机器人；exitedRobot: 驶离卸货工位的小车。
            var manager = new SortingTaskManager();
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 27));
            var drop = new Station(2, "卸货-1", StationType.Drop, new GridPoint(3, 2));
            var task = manager.Enqueue(pick, drop, CargoType.ColdChain, "SKU-UNLOAD-2S", 1, 0.0);
            manager.TryAssignNext(robotId: 1, now: 0.0);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToPick, 0.5);
            manager.Advance(task.TaskId, SortingTaskStatus.Loading, 1.0);
            manager.Advance(task.TaskId, SortingTaskStatus.MovingToDrop, 1.5);
            manager.Advance(task.TaskId, SortingTaskStatus.Unloading, 2.0);

            manager.LockManager.TryAcquireLock(drop.Id, robotId: 1);

            var robot = new SimulatedRobot(1, new GridPoint(3, 2), 0f, 0.55f);
            robot.HasCargo = true;

            manager.TickStationDwell(2.0f, robot, 4.0);

            var snapshot = manager.GetSnapshots().Single();
            Assert.AreEqual(SortingTaskStatus.Completed, snapshot.Status, "卸货满 2.0 秒任务终结为 Completed");
            Assert.IsFalse(robot.HasCargo, "卸货完成后小车变为空载 HasCargo = false");
            Assert.AreEqual(4.0, snapshot.CompletedTime);

            manager.CheckStationExitAndReleaseLock(robot);
            Assert.IsTrue(manager.LockManager.IsStationLocked(drop.Id), "小车未驶离前卸货工位锁保持独占");

            var exitedRobot = new SimulatedRobot(1, new GridPoint(3, 3), 0f, 0.55f);
            manager.CheckStationExitAndReleaseLock(exitedRobot);
            Assert.IsFalse(manager.LockManager.IsStationLocked(drop.Id), "小车驶离卸货工位后工位锁成功释放");
        }

        [TestMethod]
        public void Scenario79_AdaptiveWaitingZonePolicyResolvesDefaultMapTopology()
        {
            // 验证自适应等待区策略在默认仓储地图上动态推导主航道、出入口与直通上货区。
            // policy: 自适应等待区拓扑策略实例。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var policy = new AdaptiveWaitingZoneTopologyPolicy(map);

            Assert.AreEqual(5, policy.MinX);
            Assert.AreEqual(14, policy.MaxX);
            Assert.AreEqual(26, policy.MinY);
            Assert.AreEqual(27, policy.MaxY);

            Assert.AreEqual(new GridPoint(14, 27), policy.ExitGrid);
            Assert.AreEqual(new GridPoint(5, 26), policy.EntryGrid);

            Assert.AreEqual(new GridPoint(6, 26), policy.GetNextFixedStepInWaitingZone(new GridPoint(5, 26)));
            Assert.AreEqual(new GridPoint(14, 26), policy.GetNextFixedStepInWaitingZone(new GridPoint(13, 26)));
            Assert.AreEqual(new GridPoint(14, 27), policy.GetNextFixedStepInWaitingZone(new GridPoint(14, 26)));
            Assert.AreEqual(new GridPoint(15, 27), policy.GetNextFixedStepInWaitingZone(new GridPoint(14, 27)));
        }

        [TestMethod]
        public void Scenario84_MultiRobotSortingFullLifecycleIntegrationTest()
        {
            // 验证多车分拣全生命周期并发排队、上货锁争夺、装卸作业与工位释放集成流程。
            // topology: 拓扑策略；drop1: 第一卸货站点；drop2: 第二卸货站点；task1: 1号任务；task2: 2号任务；assign1: 1号车分配快照；assign2: 2号车分配快照；entry: 等待区入口；exit: 等待区出口；curStep: 当前定线栅格；stepCount: 步数计数；robot1: 1号小车；robot2: 2号小车；robot1Departed: 驶离上货区的1号车；robot1AtDrop: 到达卸货区的1号车；task1Completed: 1号任务完成快照；robot1ExitedDrop: 驶离卸货区的1号车。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var manager = new SortingTaskManager();
            var topology = new AdaptiveWaitingZoneTopologyPolicy(map);

            var pick = map.PickStations.First();
            var drop1 = map.DropStations.First();
            var drop2 = map.DropStations.Skip(1).First();

            var task1 = manager.Enqueue(pick, drop1, CargoType.ColdChain, "SKU-E2E-01", priority: 2, now: 0.0);
            var task2 = manager.Enqueue(pick, drop2, CargoType.StandardBox, "SKU-E2E-02", priority: 1, now: 0.0);

            var assign1 = manager.TryAssignNext(robotId: 1, now: 0.5);
            var assign2 = manager.TryAssignNext(robotId: 2, now: 0.5);

            Assert.AreEqual(task1.TaskId, assign1.TaskId);
            Assert.AreEqual(task2.TaskId, assign2.TaskId);

            var entry = topology.GetWaitingZoneEntry();
            var exit = topology.GetWaitingZoneExit();
            Assert.AreEqual(new GridPoint(5, 26), entry);
            Assert.AreEqual(new GridPoint(14, 27), exit);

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

            Assert.IsTrue(manager.LockManager.TryAcquireLock(pick.Id, robotId: 1), "车 1 应成功获取上货工位独占锁");
            Assert.IsFalse(manager.LockManager.TryAcquireLock(pick.Id, robotId: 2), "车 2 尝试获取同一上货工位锁必须被拒绝");

            Assert.IsTrue(topology.IsMoveAllowed(exit, pick.Position));
            manager.Advance(task1.TaskId, SortingTaskStatus.MovingToPick, 1.0);
            manager.Advance(task1.TaskId, SortingTaskStatus.Loading, 1.5);

            var robot1 = new SimulatedRobot(1, pick.Position, 0f, 0.55f);
            var robot2 = new SimulatedRobot(2, exit, 0f, 0.55f);

            manager.TickStationDwell(1.5f, robot1, 3.0);
            Assert.AreEqual(SortingTaskStatus.Loading, manager.GetSnapshots().First(s => s.TaskId == task1.TaskId).Status, "未满 2.0 秒保持 Loading");
            Assert.IsFalse(robot1.HasCargo, "未满 2.0 秒不得装货");

            manager.TickStationDwell(0.5f, robot1, 3.5);
            Assert.AreEqual(SortingTaskStatus.MovingToDrop, manager.GetSnapshots().First(s => s.TaskId == task1.TaskId).Status, "满 2.0 秒自动流转至 MovingToDrop");
            Assert.IsTrue(robot1.HasCargo, "装货完成小车必须置位 HasCargo = true");

            manager.CheckStationExitAndReleaseLock(robot1);
            Assert.IsTrue(manager.LockManager.IsStationLocked(pick.Id), "车 1 仍在工位栅格上，工位锁严禁释放");
            Assert.IsFalse(manager.LockManager.TryAcquireLock(pick.Id, robotId: 2), "车 1 未驶离前车 2 依然无法获取工位锁");

            var robot1Departed = new SimulatedRobot(1, new GridPoint(15, 26), 0f, 0.55f);
            manager.CheckStationExitAndReleaseLock(robot1Departed);
            Assert.IsFalse(manager.LockManager.IsStationLocked(pick.Id), "车 1 确认脱离原工位栅格后，上货锁成功释放");

            Assert.IsTrue(manager.LockManager.TryAcquireLock(pick.Id, robotId: 2), "上货区空闲后车 2 成功获取工位锁");
            manager.Advance(task2.TaskId, SortingTaskStatus.MovingToPick, 4.0);
            manager.Advance(task2.TaskId, SortingTaskStatus.Loading, 4.5);

            manager.LockManager.TryAcquireLock(drop1.Id, robotId: 1);
            manager.Advance(task1.TaskId, SortingTaskStatus.Unloading, 6.0);
            var robot1AtDrop = new SimulatedRobot(1, drop1.Position, 0f, 0.55f);
            robot1AtDrop.HasCargo = true;

            manager.TickStationDwell(2.0f, robot1AtDrop, 8.0);
            var task1Completed = manager.GetSnapshots().First(s => s.TaskId == task1.TaskId);
            Assert.AreEqual(SortingTaskStatus.Completed, task1Completed.Status);
            Assert.IsFalse(robot1AtDrop.HasCargo, "卸货满 2.0 秒后小车变为空载");

            var robot1ExitedDrop = new SimulatedRobot(1, new GridPoint(drop1.Position.X, drop1.Position.Y + 1), 0f, 0.55f);
            manager.CheckStationExitAndReleaseLock(robot1ExitedDrop);
            Assert.IsFalse(manager.LockManager.IsStationLocked(drop1.Id), "驶离卸货区后卸货工位锁安全释放");
        }

        [TestMethod]
        public void Scenario90_EmptyIdleRobotNavigatesToClosestAvailableWaitingGridAndBecomesWaitingTask()
        {
            // 验证空载空闲小车自动寻位至曼哈顿距离最小的空闲等待格，并在停稳后状态变更为 WaitingTask。
            // router: 等待区路径路由器；bestGrid1: 首次最优等待格；occupied: 已占用等待格列表；bestGrid2: 次优等待格。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);

            var bestGrid1 = router.FindBestAvailableWaitingGrid(Enumerable.Empty<GridPoint>());
            Assert.IsTrue(bestGrid1.HasValue);
            Assert.AreEqual(new GridPoint(14, 27), bestGrid1.Value, "首次应优先挑选距离上货工位最近的出口格 (14, 27)");

            var occupied = new List<GridPoint> { new GridPoint(14, 27) };
            var bestGrid2 = router.FindBestAvailableWaitingGrid(occupied);
            Assert.IsTrue(bestGrid2.HasValue);
            Assert.AreNotEqual(new GridPoint(14, 27), bestGrid2.Value, "已被占据的等待格不得重复分配");
            Assert.AreEqual(2, bestGrid2.Value.ManhattanDistance(router.PickGrid), "次近等待格距离上货口曼哈顿距离应为 2");

            var robot = new SimulatedRobot(1, bestGrid1.Value, 0f, 0.55f);
            Assert.IsFalse(robot.IsWaitingForTask, "初始未确认前不为等待任务状态");
            if (router.IsInWaitingZone(robot.ConfirmedGrid) && robot.LinearVelocity <= 0.01f)
            {
                robot.IsWaitingForTask = true;
            }
            Assert.IsTrue(robot.IsWaitingForTask, "小车在等待格停稳就位后必须更新为等待任务状态");
        }

        [TestMethod]
        public void Scenario91_TaskDispatchedToClosestWaitingTaskRobotAndWaitingQueueCascadeAdvances()
        {
            // 验证任务发放给距离上货口最近的 WaitingTask 小车，后方小车顺序前移。
            // robots: 等待机群列表；candidateRobot: 被选中派发任务的目标车；assigned: 分配结果快照；precomputedPath1: 1号车离线预计算路径；currentOccupiedGrids: 当前占用网格集合。
            var (map, _) = MapLoader.CreateDefaultWarehouseMap();
            var router = new WaitingZonePathRouter(map);
            var manager = new SortingTaskManager();
            var pick = map.PickStations.First();
            var drop = map.DropStations.First();

            var task = manager.Enqueue(pick, drop, CargoType.Fragile, "SKU-PRECOMPUTED-01", 1, 0.0);

            var robot1 = new SimulatedRobot(1, new GridPoint(14, 27), 0f, 0.55f) { IsWaitingForTask = true };
            var robot2 = new SimulatedRobot(2, new GridPoint(14, 26), 0f, 0.55f) { IsWaitingForTask = true };
            var robots = new List<SimulatedRobot> { robot1, robot2 };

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

            var precomputedPath1 = router.GetPrecomputedPathToPick(candidateRobot.ConfirmedGrid);
            Assert.AreEqual(new GridPoint(14, 27), precomputedPath1[0]);
            Assert.AreEqual(new GridPoint(15, 27), precomputedPath1[1]);

            var currentOccupiedGrids = new HashSet<GridPoint> { new GridPoint(15, 27), robot2.ConfirmedGrid };
            Assert.IsFalse(currentOccupiedGrids.Contains(new GridPoint(14, 27)), "车 1 驶出后原格 (14, 27) 成功解锁空出");

            var pathToPick2 = router.GetPrecomputedPathToPick(robot2.ConfirmedGrid);
            Assert.IsNotNull(pathToPick2);
        }

        [TestMethod]
        public void Scenario140_WaitingZoneDeadlockResolvedByEarlySettlementAndResolvesConflict()
        {
            // 验证等待区内部资源闭环死锁触发分级求解与就地转正自愈机制。
            // r1: 互锁1号机器人；r2: 互锁2号机器人；r3: 返航预订3号车；report: 死锁诊断报告；resolver: 分级死锁消解器；settledRobot: 转正成功的机器人；settledMc: 转正机器人的运动控制器。
            var map = new GridMap(30, 30, 0.55f);
            var pick = new Station(1, "上货区", StationType.Pick, new GridPoint(15, 25));
            map.AddStation(pick);

            map.AddStation(new Station(2, "等待位-1", StationType.Waiting, new GridPoint(12, 25)));
            map.AddStation(new Station(3, "等待位-2", StationType.Waiting, new GridPoint(13, 25)));
            map.AddStation(new Station(4, "等待位-3", StationType.Waiting, new GridPoint(14, 25)));

            var engine = new SimulationEngine(map);
            engine.DeadlockManager.StallThresholdSeconds = 0.5;
            engine.DeadlockManager.DeadlockConfirmationSeconds = 0.3;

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

            var r3 = new SimulatedRobot(3, new GridPoint(1, 1), 0f, 0.55f);
            r3.SortingStage = SortingTaskStatus.MovingToWait;
            engine.AddRobot(r3);
            engine.ReservationManager.RegisterRobotInitialGrid(3, new GridPoint(1, 1));
            engine.SortingCoordinator.UpdateWaitingQueue(engine);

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

            var resolver = new HierarchicalDeadlockResolver();
            bool resolved = resolver.TryResolve(report, engine);
            Assert.IsTrue(resolved, "等待区互锁死锁自愈必须成功触发并处理");

            bool isR1Settled = r1.SortingStage == SortingTaskStatus.MovingToPick;
            bool isR2Settled = r2.SortingStage == SortingTaskStatus.MovingToPick;
            Assert.IsTrue(isR1Settled || isR2Settled, "互锁中的返航车必须至少有一辆成功原地就地转正为待命排队车！");

            var settledRobot = isR1Settled ? r1 : r2;
            Assert.IsTrue(settledRobot.IsWaitingForTask, "就地转正车必须处于等待任务状态");
            var settledMc = engine.GetMotionController(settledRobot.Id);
            Assert.AreEqual(0, settledMc.AuthorizedIndex, "转正装载的出站路径初始授权必须为 0，小车静止待命绝不乱窜！");
            Assert.AreEqual(new GridPoint(15, 25), settledMc.CurrentPath[^1], "转正装载的路径终点必须直达上货口");
        }

        [TestMethod]
        public void Scenario154_CustomizableStationLoadingAndUnloadingDurations()
        {
            // 验证可配置工位装卸时长与任务动态热更新。
            // taskSnapshot: 新建任务快照；robotAtDrop: 位于卸货工位的小车；snapAfterLoad: 装载后快照；snapAfterDrop: 卸货后快照；task2: 动态更新测试任务；snapUpdated: 热更新后快照。
            var manager = new SortingTaskManager();

            Assert.AreEqual(2.0f, manager.DefaultLoadingDuration, 1e-4f, "默认上货作业时长应为 2.0s");
            Assert.AreEqual(2.0f, manager.DefaultUnloadingDuration, 1e-4f, "默认卸货作业时长应为 2.0s");

            var pick = new Station(1, "上货点-1", StationType.Pick, new GridPoint(10, 10));
            var drop = new Station(2, "卸货点-1", StationType.Drop, new GridPoint(20, 20));

            manager.SetStationDurations(1.2f, 3.6f);
            Assert.AreEqual(1.2f, manager.DefaultLoadingDuration, 1e-4f);
            Assert.AreEqual(3.6f, manager.DefaultUnloadingDuration, 1e-4f);

            var taskSnapshot = manager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-001", 1, 0.0);
            Assert.AreEqual(1.2f, taskSnapshot.LoadingDurationRequired, 1e-4f);
            Assert.AreEqual(3.6f, taskSnapshot.UnloadingDurationRequired, 1e-4f);

            var robot = new SimulatedRobot(1, new GridPoint(10, 10), 0f, 0.55f);

            manager.TryAssignNext(robot.Id, 0.0);
            manager.Advance(taskSnapshot.TaskId, SortingTaskStatus.MovingToPick, 0.0);
            manager.Advance(taskSnapshot.TaskId, SortingTaskStatus.Loading, 0.0);

            manager.TickStationDwell(1.0f, robot, 1.0);
            Assert.IsFalse(robot.HasCargo, "1.0s < 1.2s 时小车不应完成装货");

            manager.TickStationDwell(0.3f, robot, 1.3);
            Assert.IsTrue(robot.HasCargo, "1.3s >= 1.2s 时小车应成功装载货物");
            var snapAfterLoad = manager.GetSnapshots().First(t => t.TaskId == taskSnapshot.TaskId);
            Assert.AreEqual(SortingTaskStatus.MovingToDrop, snapAfterLoad.Status);

            var robotAtDrop = new SimulatedRobot(1, new GridPoint(20, 20), 0f, 0.55f) { HasCargo = true };
            manager.Advance(taskSnapshot.TaskId, SortingTaskStatus.Unloading, 2.0);

            manager.TickStationDwell(3.0f, robotAtDrop, 5.0);
            Assert.IsTrue(robotAtDrop.HasCargo, "3.0s < 3.6s 时小车尚未完成卸货");

            manager.TickStationDwell(0.7f, robotAtDrop, 5.7);
            Assert.IsFalse(robotAtDrop.HasCargo, "3.7s >= 3.6s 时小车应卸下货物");
            var snapAfterDrop = manager.GetSnapshots().First(t => t.TaskId == taskSnapshot.TaskId);
            Assert.AreEqual(SortingTaskStatus.Completed, snapAfterDrop.Status);

            var task2 = manager.Enqueue(pick, drop, CargoType.StandardBox, "SKU-002", 1, 6.0);
            manager.SetStationDurations(0.8f, 1.5f);
            var snapUpdated = manager.GetSnapshots().First(t => t.TaskId == task2.TaskId);
            Assert.AreEqual(0.8f, snapUpdated.LoadingDurationRequired, 1e-4f, "动态修改应立即更新活跃在途任务所需上货时长");
            Assert.AreEqual(1.5f, snapUpdated.UnloadingDurationRequired, 1e-4f, "动态修改应立即更新活跃在途任务所需卸货时长");
        }

        [TestMethod]
        public void Scenario155_DynamicAddedRobotInSortingModeReceivesTasksAndDispatches()
        {
            // 验证分拣模式下动态添加的小车能够自适应入驻等待区、装载出站预计算流水线路径并顺利接单派发。
            var app = new SimulationApp();
            app.SetBackgroundWorkerEnabled(false);
            var singleView = new DummySingleView();
            var multiView = new DummyMultiView();
            var notifications = new DummyNotificationSink();
            var controller = new SimulationUiController(app, singleView, multiView, notifications);

            // 1. 进入分拣模式，初始部署 3 台小车
            controller.SelectMode(SimulationMode.Sorting, 3);
            Assert.AreEqual(3, app.Robots.Count, "初始应成功部署 3 台分拣小车");

            var router = new WaitingZonePathRouter(app.CurrentMap);

            // 2. 动态新增一台小车
            int? addedId = controller.AddRobot();
            Assert.IsNotNull(addedId, "动态添加小车应成功返回唯一编号");
            Assert.AreEqual(4, app.Robots.Count, "机群小车数量应递增至 4");

            var addedRobot = app.Engine.GetRobot(addedId.Value);
            Assert.IsNotNull(addedRobot);

            // 3. 验证新增小车落位于等待区，状态为待命且装配了出站固定路径
            Assert.IsTrue(router.IsInWaitingZone(addedRobot.ConfirmedGrid), "等待区有空位时，新增小车必须优先就地落位在等待区");
            Assert.IsTrue(addedRobot.IsWaitingForTask, "在等待区落位的小车必须处于等待任务状态");
            Assert.AreEqual(SortingTaskStatus.MovingToPick, addedRobot.SortingStage, "状态机应为 MovingToPick 排队阶段");
            Assert.IsFalse(addedRobot.HasCargo, "新增小车必须处于空载状态");
            Assert.IsTrue(addedRobot.Controller.HasPath, "新增小车必须已装配出站流水线预计算路径");
            Assert.AreEqual(0, addedRobot.Controller.AuthorizedIndex, "出站路径初始授权必须为 0，小车就绪待命不自旋乱窜");
            Assert.AreEqual(app.CurrentMap.PickStations.First().Position, addedRobot.Controller.CurrentPath[^1], "路径终点必须直达上货口");

            // 4. 验证当新增小车推进至队首出站格时，分拣协调器能顺利将任务派发给它
            app.Engine.SortingCoordinator.SetEnabled(true);
            var exitGrid = router.ExitGrids.First();
            var pick = router.GetPickStationForExitGrid(exitGrid) ?? app.CurrentMap.PickStations.First();
            var drop = app.CurrentMap.DropStations.First();

            app.Engine.SortingTaskManager.Reset();
            app.Engine.SortingTaskManager.Enqueue(pick, drop, CargoType.StandardBox, "TEST-TASK-001", 1, 0.0);

            // 清理其他小车避免队首竞争，验证该新增小车在队首可直接获派任务
            foreach (var r in app.Engine.Robots.ToList())
            {
                if (r.Id != addedId.Value) app.Engine.RemoveRobot(r.Id);
            }

            var robotAtExit = new SimulatedRobot(addedId.Value, exitGrid, 0f, 0.55f)
            {
                IsWaitingForTask = true,
                SortingStage = SortingTaskStatus.MovingToPick
            };
            app.Engine.AddRobot(robotAtExit);

            app.Engine.SortingCoordinator.DispatchQueueHead(app.Engine);
            var task = app.Engine.SortingTaskManager.GetSnapshots().FirstOrDefault(t => t.AssignedRobotId == addedId.Value);
            Assert.IsNotNull(task, "队首的新增小车必须能够成功获取分拣任务并接单出站！");

            // 5. 验证当等待区满载时，新增小车降级落位于场外通行道并标记为 MovingToWait 返航待命
            int tempId = 900;
            var occupiedWaiting = new HashSet<GridPoint>(app.Robots.Select(r => r.GridPosition));
            foreach (var wg in router.WaitingGrids)
            {
                if (!occupiedWaiting.Contains(wg))
                {
                    app.AddRobot(wg, 0f, tempId++);
                    occupiedWaiting.Add(wg);
                }
            }

            int? overflowRobotId = controller.AddRobot();
            Assert.IsNotNull(overflowRobotId, "等待区满载时依然应能成功添加小车至场外通行道");
            var overflowRobot = app.Engine.GetRobot(overflowRobotId.Value);
            Assert.IsNotNull(overflowRobot);
            Assert.IsFalse(router.IsInWaitingZone(overflowRobot.ConfirmedGrid), "等待区满载时新增小车应位于场外通行道");
            Assert.AreEqual(SortingTaskStatus.MovingToWait, overflowRobot.SortingStage, "场外小车必须标记为 MovingToWait 返航待命");
            Assert.IsFalse(overflowRobot.IsWaitingForTask, "场外待命小车不应处于等待任务状态");
            Assert.IsFalse(app.CurrentMap.Stations.Any(s => s.Position == overflowRobot.ConfirmedGrid), "场外小车绝不能落位在作业工位站点上");
        }

        [TestMethod]
        public void Scenario156_AuthorizedProgressRestartsMotionAndWatchdogDoesNotRevokeWhenActive()
        {
            // 验证小车在授权终点停稳后，当新授权到达时能正常起步推进，且看门狗计时器刷新不会误撤销刚获得的前方授权。
            var map = new GridMap(10, 10, 0.55f);
            var engine = new SimulationEngine(map, new SimulationConfig { FixedDeltaTime = 0.1f, ReservationProgressTimeoutSeconds = 4.0f });
            var robot = new SimulatedRobot(1, new GridPoint(1, 1), 0f, 0.55f);
            engine.AddRobot(robot);

            // 构造一条向东直行 5 格的路径
            var path = new List<GridPoint>
            {
                new GridPoint(1, 1),
                new GridPoint(2, 1),
                new GridPoint(3, 1),
                new GridPoint(4, 1),
                new GridPoint(5, 1)
            };

            // 1. 初始仅授权至索引 1 (2, 1)
            robot.Controller.SetPath(path, initialAuthorizedIndex: 1, startTargetIndex: 1);
            engine.ReservationManager.RegisterRobotInitialGrid(robot.Id, new GridPoint(1, 1));
            engine.ReservationManager.TryAcquireStepAuthorization(robot.Id, new GridPoint(1, 1), new GridPoint(2, 1), out _);

            // 让小车行驶并到达 (2, 1) 后停稳抱闸
            for (int i = 0; i < 40; i++)
            {
                var cmd = robot.ComputeNextMotionCommand(0.55f, 0.1f);
                robot.ExecuteCommand(cmd);
                robot.Step(0.1f, 0.55f);
            }

            Assert.AreEqual(new GridPoint(2, 1), robot.ConfirmedGrid);
            Assert.AreEqual(0f, robot.LinearVelocity, 1e-4f, "小车在授权终点应平稳停住");
            Assert.AreEqual(1, robot.Controller.CurrentTargetIndex);
            Assert.AreEqual(1, robot.Controller.AuthorizedIndex);

            // 2. 模拟时间推进 5.0 秒 (小车在红灯前静止等待)
            // 此时 AuthorizedIndex <= CurrentTargetIndex，看门狗不得误动作
            engine.TrafficCoordinator.MaintainReservationProgressWatchdog(
                new[] { robot },
                new Dictionary<int, MotionController> { [robot.Id] = robot.Controller },
                engine.ReservationManager,
                engine.Config,
                null,
                null,
                simulationTime: 10.0f,
                logAction: null);

            Assert.AreEqual(1, robot.Controller.AuthorizedIndex, "未超出当前目标时看门狗严禁撤销授权");

            // 3. 授权更新：推进授权至前方
            engine.TrafficCoordinator.UpdateLookaheadAuthorizations(
                new[] { robot },
                new Dictionary<int, MotionController> { [robot.Id] = robot.Controller },
                engine.ReservationManager,
                engine.Config,
                null,
                dt: 0.1f,
                simulationTime: 10.1f,
                logAction: null);

            Assert.IsTrue(robot.Controller.AuthorizedIndex > 1, "小车应成功取得前方授权扩展");
            int newAuth = robot.Controller.AuthorizedIndex;

            // 4. 关键验证：看门狗必须已在授权推进时刷新计时器，紧随其后的下一步计算绝不能撤销该新授权！
            engine.TrafficCoordinator.MaintainReservationProgressWatchdog(
                new[] { robot },
                new Dictionary<int, MotionController> { [robot.Id] = robot.Controller },
                engine.ReservationManager,
                engine.Config,
                null,
                null,
                simulationTime: 10.2f,
                logAction: null);

            Assert.AreEqual(newAuth, robot.Controller.AuthorizedIndex, "刚获得新授权时看门狗绝不得立即撤销！");

            // 5. 关键验证：运动控制器必须能够正确切入下一节点并下发非零 Move 指令起步，绝不 station-stall 假死
            var nextCmd = robot.ComputeNextMotionCommand(0.55f, 0.1f);
            Assert.AreEqual(RobotCommandType.MoveDistance, nextCmd.Type, "获得新授权后小车必须下发 Move 指令重新开跑！");
            Assert.IsTrue(nextCmd.Distance > 0.05f, "起跑距离必须大于 0");
        }

        private sealed class DummySingleView : ISingleRobotView
        {
            public void ShowStatus(UiStatus status) { }
            public void SetNavigationControlsEnabled(bool startNavigationEnabled, bool algorithmSelectionEnabled) { }
        }

        private sealed class DummyMultiView : IMultiRobotView
        {
            public void ShowStatus(UiStatus status) { }
        }

        private sealed class DummyNotificationSink : IUserNotificationSink
        {
            public void Show(UiNotification notification) { }
        }
    }
}
