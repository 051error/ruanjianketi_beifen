using System;
using System.Threading.Tasks;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Robots;
using WarehouseGridSimulation.Core.Tasks;
using WarehouseGridSimulation.Skia.Http;
using WarehouseGridSimulation.Wes.Services.Grpc;

namespace WarehouseGridSimulation.Tests
{
    [TestClass]
    public class GrpcRobotMonitoringTests
    {
        [TestMethod]
        public async Task RcsGrpcServer_EndToEnd_GetRobotStatusList()
        {
            var app = new SimulationApp();
            app.SetBackgroundWorkerEnabled(false);
            app.CurrentMode = SimulationMode.Sorting;

            int port = 5933; // 测试专属 gRPC 端口
            using var grpcServer = new RcsGrpcServer(app, port);
            await grpcServer.StartAsync();

            using var grpcClient = new GrpcRobotMonitorClient($"http://localhost:{port}", timeoutSeconds: 3);

            try
            {
                // 1. 初次查询机器人列表
                var res1 = await grpcClient.GetRobotStatusListAsync();
                Assert.IsNotNull(res1);
                Assert.IsTrue(res1.Success, res1.ErrorMessage);
                Assert.AreEqual("Sorting", res1.ActiveMode);
                Assert.AreEqual(app.Robots.Count, res1.TotalCount);

                // 2. 动态向仿真机群添加机器人并下发任务
                int? newRobotId = app.AddRobot(new GridPoint(5, 5));
                Assert.IsNotNull(newRobotId);

                var (success, task, _, _) = app.HandleExternalCreateTask("上货区", "卸货区-1", "GRPC-TASK-001");
                Assert.IsTrue(success);

                // 3. 再次通过 gRPC 查询，验证最新状态
                var res2 = await grpcClient.GetRobotStatusListAsync();
                Assert.IsTrue(res2.Success);
                Assert.AreEqual(app.Robots.Count, res2.TotalCount);
                Assert.IsTrue(res2.Robots.Count >= 2);

                var r = res2.Robots[0];
                Assert.IsTrue(r.Battery > 0, "电量应大于 0");
                Assert.IsNotNull(r.StatusText, "状态文本不应为空");
            }
            finally
            {
                await grpcServer.StopAsync();
            }
        }
    }
}
