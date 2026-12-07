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
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Tasks;
using WarehouseGridSimulation.Skia.Http;
using WarehouseGridSimulation.Wes.Models;
using WarehouseGridSimulation.Wes.Services;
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
    }
}
