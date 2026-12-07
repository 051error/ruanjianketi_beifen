using System;
using System.Net;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Tasks;
using WarehouseGridSimulation.Skia.Http;
using WarehouseGridSimulation.Wes.Models;
using WarehouseGridSimulation.Wes.Services;
using WarehouseGridSimulation.Wes.Services.Sockets;

namespace WarehouseGridSimulation.Tests
{
    [TestClass]
    public class TcpUdpCommunicationTests
    {
        [TestMethod]
        public async Task RcsTcpServer_EndToEnd_DispatchQueryAndStations()
        {
            var app = new SimulationApp();
            app.SetBackgroundWorkerEnabled(false);
            app.CurrentMode = SimulationMode.Sorting;

            int port = 5931; // 测试专属 TCP 端口
            using var tcpServer = new RcsTcpServer(app, port);
            await tcpServer.StartAsync();

            var tcpClient = new TcpRcsTaskClient("127.0.0.1", port, timeoutSeconds: 3);

            try
            {
                // 1. 获取站点测试
                var stations = await tcpClient.GetStationsAsync();
                Assert.IsNotNull(stations);
                Assert.IsTrue(stations.Count > 0, "TCP 必须能正常读取当前地图站点");

                // 2. 任务下发测试 (dispatch)
                string taskId = "TCP-TEST-001";
                var dispatchRes = await tcpClient.DispatchTaskAsync(new RcsTaskDispatchRequest
                {
                    TaskId = taskId,
                    Source = "上货区",
                    Destination = "卸货区-1",
                    TaskType = "Move"
                });

                Assert.IsTrue(dispatchRes.Success, dispatchRes.Message);
                Assert.AreEqual(WesTaskStatus.Pending, dispatchRes.Status);

                // 3. 幂等测试：同 ID 同内容再发一次
                var dupRes = await tcpClient.DispatchTaskAsync(new RcsTaskDispatchRequest
                {
                    TaskId = taskId,
                    Source = "上货区",
                    Destination = "卸货区-1"
                });
                Assert.IsTrue(dupRes.Success, "TCP 同 ID 同内容重复提交应保持幂等成功");

                // 4. 冲突测试：同 ID 不同终点
                var conflictRes = await tcpClient.DispatchTaskAsync(new RcsTaskDispatchRequest
                {
                    TaskId = taskId,
                    Source = "上货区",
                    Destination = "卸货区-2"
                });
                Assert.IsFalse(conflictRes.Success);
                Assert.IsTrue(conflictRes.IsConflict, "同 ID 不同内容应返回冲突");

                // 5. 状态查询测试 (query)
                var queryRes = await tcpClient.QueryTaskStatusAsync(taskId);
                Assert.IsTrue(queryRes.Success);
                Assert.AreEqual(taskId, queryRes.TaskId);
                Assert.AreEqual(WesTaskStatus.Pending, queryRes.Status);

                // 6. 查不存在的任务
                var notFoundRes = await tcpClient.QueryTaskStatusAsync("NOT-EXIST-TASK");
                Assert.IsFalse(notFoundRes.Success);
                Assert.IsTrue(notFoundRes.IsNotFound);
            }
            finally
            {
                await tcpServer.StopAsync();
            }
        }

        [TestMethod]
        public async Task RcsUdpServer_EndToEnd_DispatchQueryAndStations()
        {
            var app = new SimulationApp();
            app.SetBackgroundWorkerEnabled(false);
            app.CurrentMode = SimulationMode.Sorting;

            int port = 5932; // 测试专属 UDP 端口
            using var udpServer = new RcsUdpServer(app, port);
            await udpServer.StartAsync();

            var udpClient = new UdpRcsTaskClient("127.0.0.1", port, timeoutSeconds: 3);

            try
            {
                // 1. 获取站点测试
                var stations = await udpClient.GetStationsAsync();
                Assert.IsNotNull(stations);
                Assert.IsTrue(stations.Count > 0, "UDP 必须能正常读取当前地图站点");

                // 2. 任务下发测试 (dispatch)
                string taskId = "UDP-TEST-001";
                var dispatchRes = await udpClient.DispatchTaskAsync(new RcsTaskDispatchRequest
                {
                    TaskId = taskId,
                    Source = "上货区",
                    Destination = "卸货区-1",
                    TaskType = "Move"
                });

                Assert.IsTrue(dispatchRes.Success, dispatchRes.Message);
                Assert.AreEqual(WesTaskStatus.Pending, dispatchRes.Status);

                // 3. 幂等测试：同 ID 同内容
                var dupRes = await udpClient.DispatchTaskAsync(new RcsTaskDispatchRequest
                {
                    TaskId = taskId,
                    Source = "上货区",
                    Destination = "卸货区-1"
                });
                Assert.IsTrue(dupRes.Success, "UDP 幂等提交应成功");

                // 4. 冲突测试：同 ID 不同终点
                var conflictRes = await udpClient.DispatchTaskAsync(new RcsTaskDispatchRequest
                {
                    TaskId = taskId,
                    Source = "上货区",
                    Destination = "卸货区-2"
                });
                Assert.IsFalse(conflictRes.Success);
                Assert.IsTrue(conflictRes.IsConflict, "UDP 冲突应正确识别");

                // 5. 状态查询测试 (query)
                var queryRes = await udpClient.QueryTaskStatusAsync(taskId);
                Assert.IsTrue(queryRes.Success);
                Assert.AreEqual(taskId, queryRes.TaskId);
                Assert.AreEqual(WesTaskStatus.Pending, queryRes.Status);
            }
            finally
            {
                await udpServer.StopAsync();
            }
        }

        [TestMethod]
        public void ProtocolRoutingRcsClient_Switching_RoutesToSelectedProtocol()
        {
            var httpClient = new HttpRcsTaskClient(new System.Net.Http.HttpClient { BaseAddress = new Uri("http://localhost:5000/") });
            var tcpClient = new TcpRcsTaskClient("127.0.0.1", 5001);
            var udpClient = new UdpRcsTaskClient("127.0.0.1", 5002);

            var routingClient = new ProtocolRoutingRcsClient(httpClient, tcpClient, udpClient, "Http");

            // 验证初始状态
            Assert.AreEqual(RcsProtocolType.Http, routingClient.ActiveProtocol);
            Assert.AreEqual("HTTP", routingClient.ActiveProtocolName);
            Assert.AreEqual(5000, routingClient.ActivePort);

            // 切换到 TCP
            routingClient.ActiveProtocol = RcsProtocolType.Tcp;
            Assert.AreEqual(RcsProtocolType.Tcp, routingClient.ActiveProtocol);
            Assert.AreEqual("TCP", routingClient.ActiveProtocolName);
            Assert.AreEqual(5001, routingClient.ActivePort);

            // 切换到 UDP
            routingClient.ActiveProtocol = RcsProtocolType.Udp;
            Assert.AreEqual(RcsProtocolType.Udp, routingClient.ActiveProtocol);
            Assert.AreEqual("UDP", routingClient.ActiveProtocolName);
            Assert.AreEqual(5002, routingClient.ActivePort);
        }
    }
}
