using System.Collections.Generic;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Core.Traffic;

namespace WarehouseGridSimulation.Tests
{
    [TestClass]
    public class PathPlanningTests
    {
        [TestMethod]
        public void Scenario2_AStarPathFindingAndUnreachable()
        {
            // 验证 A* 最短路径搜索及不可达目标判定。
            // map: 10x10 网格地图；planner: A* 算法规划器；start: 规划起点；goal: 规划目标；result: 规划结果对象；trappedGoal: 被障碍物围困的目标坐标；unreachableResult: 不可达情况下的规划结果。
            var map = new GridMap(10, 10, 0.55f);
            var planner = new AStarPlanner();

            var start = new GridPoint(1, 1);
            var goal = new GridPoint(1, 5);
            var result = planner.PlanPath(map, start, goal);

            Assert.IsTrue(result.Success);
            Assert.IsNotNull(result.Path);
            Assert.AreEqual(5, result.Path.Count);
            Assert.AreEqual(start, result.Path[0]);
            Assert.AreEqual(goal, result.Path[^1]);

            var trappedGoal = new GridPoint(8, 8);
            map.SetObstacle(new GridPoint(7, 8), true);
            map.SetObstacle(new GridPoint(9, 8), true);
            map.SetObstacle(new GridPoint(8, 7), true);
            map.SetObstacle(new GridPoint(8, 9), true);

            var unreachableResult = planner.PlanPath(map, start, trappedGoal);
            Assert.IsFalse(unreachableResult.Success);
            Assert.IsTrue(unreachableResult.ErrorMessage.Contains("未找到") || unreachableResult.ErrorMessage.Contains("不可达"));
        }

        [TestMethod]
        public void Scenario13_DijkstraPathFindingAndUnreachable()
        {
            // 验证 Dijkstra 规划器能找到合法最短路径并在死路时安全报错。
            // dijkstra: 待测试的 Dijkstra 算法规划器实例。
            var map = new GridMap(10, 10, 0.55f);
            var dijkstra = new DijkstraPlanner();

            var start = new GridPoint(1, 1);
            var goal = new GridPoint(1, 6);
            var result = dijkstra.PlanPath(map, start, goal);

            Assert.IsTrue(result.Success, "Dijkstra 应成功规划可行路径");
            Assert.AreEqual(6, result.Path.Count);
            Assert.AreEqual(start, result.Path[0]);
            Assert.AreEqual(goal, result.Path[^1]);

            var trappedGoal = new GridPoint(8, 8);
            map.SetObstacle(new GridPoint(7, 8), true);
            map.SetObstacle(new GridPoint(9, 8), true);
            map.SetObstacle(new GridPoint(8, 7), true);
            map.SetObstacle(new GridPoint(8, 9), true);

            var trappedResult = dijkstra.PlanPath(map, start, trappedGoal);
            Assert.IsFalse(trappedResult.Success, "目标被死锁围困时 Dijkstra 应返回规划失败");
        }

        [TestMethod]
        public void Scenario14_AStarTurnCostHeuristicMinimizesTurns()
        {
            // 验证 A* 在对角目标场景下优先选择单次折线的少拐弯路径。
            // turns: 规划路径中转向节点的累计次数；dx1: 前一段路径在水平轴的位移增量；dy1: 前一段路径在垂直轴的位移增量；dx2: 后一段路径在水平轴的位移增量；dy2: 后一段路径在垂直轴的位移增量。
            var map = new GridMap(10, 10, 0.55f);
            var planner = new AStarPlanner();

            var start = new GridPoint(1, 1);
            var goal = new GridPoint(5, 5);
            var result = planner.PlanPath(map, start, goal);

            Assert.IsTrue(result.Success, "A* 应成功找到可行路径");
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

            Assert.AreEqual(1, turns, "在开阔网格对角导航场景下，带转向成本启发式的 A* 应规划出仅有 1 次拐弯的最优路线");
        }

        [TestMethod]
        public void Scenario17_LongDiagonalPathIsStrictLShaped()
        {
            // 验证带朝向状态与转向惩罚的 A* 在大跨度对角网格下规划出拐弯次数严格为 1 的标准 L 型路径。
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

        [TestMethod]
        public void Scenario18_AStarAndDijkstraCostFunctionDistinction()
        {
            // 验证 A* 将转向纳入综合代价，而 Dijkstra 严格以网格跳数为步长代价。
            // astar: A* 规划器；astarResult: A* 规划返回对象；dijkstraResult: Dijkstra 规划返回对象。
            var map = new GridMap(30, 30, 0.55f);
            var astar = new AStarPlanner();
            var dijkstra = new DijkstraPlanner();

            var start = new GridPoint(1, 1);
            var goal = new GridPoint(8, 8);

            var astarResult = astar.PlanPath(map, start, goal);
            var dijkstraResult = dijkstra.PlanPath(map, start, goal);

            Assert.IsTrue(astarResult.Success);
            Assert.IsTrue(dijkstraResult.Success);

            Assert.AreEqual(14.0f, dijkstraResult.Cost, 1e-4f, "Dijkstra 代价函数应严格等于曼哈顿拓扑步数 14.0");
            Assert.AreEqual(14.7f, astarResult.Cost, 1e-4f, "A* 代价函数包含步长与转向惩罚");
        }

        [TestMethod]
        public void Scenario34_PluggableMultiAgentPlanners_CBS_ECBS_WHCA()
        {
            // 验证 CBS、ECBS、CA*、WHCA* 独立规划器实现 IMultiAgentPathPlanner 接口并可自由插拔调度。
            // tasks: 十字交叉冲突任务列表；ecbsPlanner: 独立ECBS规划器；whcaPlanner: 独立WHCA*规划器；cbsPlanner: 独立CBS规划器；caPlanner: 独立CA*规划器；registryEcbs: 注册中心获取的规划器实例；facadeResult: 门面调度多机规划结果；customPlanner: 自定义第三方规划器。
            var map = new GridMap(15, 15, 0.55f);
            var tasks = new List<AgentTask>
            {
                new AgentTask(1, new GridPoint(2, 6), new GridPoint(10, 6)),
                new AgentTask(2, new GridPoint(6, 2), new GridPoint(6, 10))
            };

            IMultiAgentPathPlanner ecbsPlanner = new EcbsPlanner();
            var ecbsResult = ecbsPlanner.Plan(map, tasks, new MultiAgentPlanOptions { EcbsSuboptimality = 1.30, TimeoutMilliseconds = 3000 });
            Assert.IsTrue(ecbsResult.Success, $"ECBS 应成功消解交叉冲突: {ecbsResult.Message}");
            Assert.AreEqual(2, ecbsResult.AgentPaths.Count);
            Assert.AreEqual(new GridPoint(2, 6), ecbsResult.AgentPaths[0][0]);
            Assert.AreEqual(new GridPoint(10, 6), ecbsResult.AgentPaths[0][^1]);
            Assert.AreEqual(new GridPoint(6, 2), ecbsResult.AgentPaths[1][0]);
            Assert.AreEqual(new GridPoint(6, 10), ecbsResult.AgentPaths[1][^1]);

            IMultiAgentPathPlanner whcaPlanner = new WhcaStarPlanner();
            var whcaResult = whcaPlanner.Plan(map, tasks, new MultiAgentPlanOptions { WhcaWindowK = 16, TimeoutMilliseconds = 3000 });
            Assert.IsTrue(whcaResult.Success, $"WHCA* 应成功规划无冲突时空路径: {whcaResult.Message}");
            Assert.AreEqual(2, whcaResult.AgentPaths.Count);

            IMultiAgentPathPlanner cbsPlanner = new CbsPlanner();
            var cbsResult = cbsPlanner.Plan(map, tasks, new MultiAgentPlanOptions { TimeoutMilliseconds = 3000 });
            Assert.IsTrue(cbsResult.Success, $"CBS 应成功规划最优无冲突时空路径: {cbsResult.Message}");
            Assert.AreEqual(2, cbsResult.AgentPaths.Count);

            IMultiAgentPathPlanner caPlanner = new CAStarPlanner();
            var caResult = caPlanner.Plan(map, tasks, new MultiAgentPlanOptions { TimeoutMilliseconds = 3000 });
            Assert.IsTrue(caResult.Success, $"CA* 应成功规划无冲突时空路径: {caResult.Message}");
            Assert.AreEqual(2, caResult.AgentPaths.Count);

            Assert.AreEqual(4, MultiAgentPlannerRegistry.GetAll().Count, "注册中心应默认内置 4 大核心规划算法");
            var registryEcbs = MultiAgentPlannerRegistry.Get("ECBS");
            Assert.IsNotNull(registryEcbs);
            Assert.AreEqual("ECBS", registryEcbs.Id);

            var app = new SimulationApp();
            app.Engine.MultiAgentPathPlanner = new EcbsPlanner();
            var facadeResult = app.PlanMultiAgentPaths(tasks);
            Assert.IsTrue(facadeResult.Success, "通过门面直接调用多机规划应成功返回结果");

            var customPlanner = new WhcaStarPlanner();
            MultiAgentPlannerRegistry.Register(customPlanner);
            Assert.AreSame(customPlanner, MultiAgentPlannerRegistry.Get("WHCAStar"));
        }

        [TestMethod]
        public void Scenario89_WaitingZonePathRouterPrecomputesAllPathsAtMapLoad()
        {
            // 验证地图导入期用 A* 预计算出所有等待区栅格到达上货口的固定路径并缓存。
            // router: 等待区路径预计算路由器实例；path: 单个等待格到上货工位的离线规划路径列表。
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

                for (int i = 0; i < path.Count - 1; i++)
                {
                    Assert.AreEqual(1, path[i].ManhattanDistance(path[i + 1]), "路径上相邻栅格必须连续");
                    Assert.IsFalse(map.IsObstacle(path[i]), "路径上的栅格绝不能为障碍物");
                }
            }
        }
    }
}
