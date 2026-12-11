using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;

namespace WarehouseGridSimulation.Tests
{
    [TestClass]
    public class MapAndConfigTests
    {
        [TestMethod]
        public void SimulationFileLogger_AppendsTimestampedEntries()
        {
            // 验证本地仿真文件日志记录器追加带时间戳的日志条目。
            // directory: 临时日志存放目录；logger: 仿真文件日志记录器实例；text: 读取出的日志文件文本内容。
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
            // 验证地图保存到文件及重新加载后的数据一致性。
            // path: 临时地图文件路径；reloaded: 重新加载还原的地图数据对象。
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
        public void Scenario1_JsonMapLoadingAndValidation()
        {
            // 验证合法 JSON 地图的加载以及非法地图边界与坐标重叠校验。
            // validJson: 合法地图JSON文本；map: 解析生成的网格地图对象；invalidData: 包含越界与重叠的非法地图数据；isValid: 校验合法性结果布尔值；errors: 校验错误信息列表。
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

            var invalidData = new MapData
            {
                Width = 10,
                Height = 10,
                CellSizeMeters = 0.55f,
                Obstacles = new List<PointDto> { new PointDto { X = 15, Y = 15 } },
                Stations = new List<StationDto> { new StationDto { Id = 1, Name = "St1", Type = "Pick", X = 20, Y = 20 } },
                InitialRobots = new List<RobotInitialDto>
                {
                    new RobotInitialDto { Id = 1, X = 2, Y = 2, Orientation = "Right" },
                    new RobotInitialDto { Id = 2, X = 2, Y = 2, Orientation = "Right" }
                }
            };

            bool isValid = MapLoader.Validate(invalidData, out var errors);
            Assert.IsFalse(isValid);
            Assert.IsTrue(errors.Any(e => e.Contains("障碍物坐标越界")));
            Assert.IsTrue(errors.Any(e => e.Contains("坐标越界")));
            Assert.IsTrue(errors.Any(e => e.Contains("重叠")));

            var invalidSizeData = new MapData { Width = -5, Height = 10 };
            Assert.IsFalse(MapLoader.Validate(invalidSizeData, out var sizeErrors));
            Assert.IsTrue(sizeErrors.Any(e => e.Contains("尺寸非法")));
        }

        [TestMethod]
        public void Scenario30_DefaultMapLayoutAndStationVerification()
        {
            // 验证默认地图上货区、等待区与双排等距卸货区布局完备性。
            // app: 仿真门面应用实例；picks: 上货区站点列表；drops: 卸货区站点列表；waitings: 等待区站点列表；r: 默认配置的初始机器人实体。
            var app = new SimulationApp();
            var map = app.CurrentMap;

            Assert.IsNotNull(map);
            Assert.AreEqual(30, map.Width);
            Assert.AreEqual(30, map.Height);

            var picks = map.PickStations.ToList();
            Assert.AreEqual(1, picks.Count, "默认地图应仅设置 1 个上货区");
            var pickStation = picks[0];
            Assert.AreEqual(new GridPoint(15, 27), pickStation.Position, "上货区应位于下方正中间 (15, 27)");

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

            Assert.AreEqual(3, row2Drops[0].Position.Y - row1Drops[0].Position.Y - 1, "两排卸货区中间应严格间隔 3 行栅格");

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

            var r = app.Engine.GetRobot(1);
            Assert.IsNotNull(r);
            Assert.AreEqual(new GridPoint(15, 27), r.ConfirmedGrid, "初始机器人应部署在上货区");
            float expectedHeading = -(float)Math.PI * 0.5f;
            Assert.IsTrue(Math.Abs(Pose2D.AngleDifference(expectedHeading, r.Position.Heading)) < 0.05f, "初始机器人朝向应为正上方");
        }

        [TestMethod]
        public void Scenario74_MapsDirectoryWarehouseLogisticsMapLoadsAndValidates()
        {
            // 验证真实仓储物流地图文件成功加载且包含完整站点与机器人配置。
            // baseDir: 运行基目录；dir: 目录信息对象；mapsDir: maps 目录物理路径；warehouseMapPath: 地图文件路径。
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
    }
}
