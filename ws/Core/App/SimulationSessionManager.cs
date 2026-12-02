using System;
using System.Collections.Generic;
using System.Linq;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Map;
using WarehouseGridSimulation.Core.Robots;

namespace WarehouseGridSimulation.Core.App
{
    /// <summary>
    /// 仿真会话与部署管理服务 (SimulationSessionManager)。
    /// 统一负责地图文件解析、引擎实例初始化挂接、航向文本换算、机群批量部署、首车复位及搬运任务创建。
    /// </summary>
    public class SimulationSessionManager
    {
        public static float ParseHeading(string orientation)
        {
            // 将地图方向文本转换为机器人初始弧度航向。
            // orientation: 地图数据中定义的方向文本。
            if (string.Equals(orientation, "Up", StringComparison.OrdinalIgnoreCase)) return -(float)Math.PI * 0.5f;
            if (string.Equals(orientation, "Right", StringComparison.OrdinalIgnoreCase)) return 0f;
            if (string.Equals(orientation, "Down", StringComparison.OrdinalIgnoreCase)) return (float)Math.PI * 0.5f;
            if (string.Equals(orientation, "Left", StringComparison.OrdinalIgnoreCase)) return (float)Math.PI;
            return 0f;
        }

        public SimulationEngine CreateEngineWithMap(
            GridMap map,
            MapData data,
            bool backgroundWorkerEnabled,
            WarehouseGridSimulation.Core.Traffic.ThreeGridDelayReleaseMode delayReleaseMode)
        {
            // 根据网格地图与初始数据构建并配置新的仿真引擎实例。
            // map: 用于创建引擎的网格地图; data: 地图及初始机器人的数据; backgroundWorkerEnabled: 是否启用后台物理步进; delayReleaseMode: 终点资源释放策略。
            var engine = new SimulationEngine(map, new SimulationConfig
            {
                EnableBackgroundWorker = backgroundWorkerEnabled,
                DelayReleaseMode = delayReleaseMode
            });

            if (data?.InitialRobots != null)
            {
                foreach (var robotData in data.InitialRobots)
                {
                    engine.AddRobot(new SimulatedRobot(
                        robotData.Id,
                        new GridPoint(robotData.X, robotData.Y),
                        ParseHeading(robotData.Orientation),
                        map.CellSizeMeters));
                }
            }

            return engine;
        }

        public bool DeployFleet(IReadOnlyList<RobotSpawn> spawns, SimulationEngine engine, GridMap currentMap)
        {
            // 使用值对象描述的初始位姿部署新的机器人机群。
            // spawns: 每台机器人的编号、栅格和航向配置; engine: 当前仿真引擎实例; currentMap: 当前网格地图模型。
            if (engine == null || currentMap == null) return false;
            var robots = spawns?.Select(spawn => new SimulatedRobot(spawn.Id, spawn.Grid, spawn.Heading, currentMap.CellSizeMeters)).ToList();
            engine.SetRobots(robots);
            return true;
        }

        public bool ResetPrimaryRobotToInitialPose(SimulationEngine engine, GridMap currentMap, MapData currentMapData, out GridPoint initialGrid)
        {
            // 将机群完全重置为单机器人并部署于地图定义的初始位姿。
            // currentMapData: 当前地图元数据; initialGrid: 返回复位使用的初始栅格。
            initialGrid = new GridPoint(currentMapData?.InitialRobots?.FirstOrDefault()?.X ?? 15, currentMapData?.InitialRobots?.FirstOrDefault()?.Y ?? 27);
            if (engine == null || currentMap == null) return false;

            // 取消当前所有机器人的导航
            foreach (var r in engine.Robots)
            {
                engine.CancelNavigation(r.Id);
            }

            string initialOrientation = currentMapData?.InitialRobots?.FirstOrDefault()?.Orientation ?? "Up";
            float initialHeading = ParseHeading(initialOrientation);
            int primaryId = currentMapData?.InitialRobots?.FirstOrDefault()?.Id ?? 1;

            var singleRobot = new SimulatedRobot(primaryId, initialGrid, initialHeading, currentMap.CellSizeMeters);
            engine.SetRobots(new[] { singleRobot });
            return true;
        }

        public bool CreateTransportTask(int pickStationId, int dropStationId, int priority, SimulationEngine engine)
        {
            // 创建指定取放站点之间的搬运任务。
            // pickStationId: 上货站点编号; dropStationId: 卸货站点编号; priority: 任务优先级。
            if (engine == null) return false;
            var pick = engine.Map.GetStation(pickStationId);
            var drop = engine.Map.GetStation(dropStationId);
            if (pick == null || drop == null)
            {
                engine.Log($"[创建任务失败] 站点 ID 无效: Pick={pickStationId}, Drop={dropStationId}");
                return false;
            }
            var task = engine.TaskManager.CreateTask(pick, drop, priority);
            engine.Log($"创建搬运任务 #{task.Id}: [{pick.Name}] -> [{drop.Name}] (优先级 P{priority})");
            engine.PublishSnapshot();
            return true;
        }

        public bool CreateRandomTask(SimulationEngine engine)
        {
            // 使用随机上货和卸货站点创建搬运任务。
            if (engine == null) return false;
            var picks = engine.Map.PickStations.ToList();
            var drops = engine.Map.DropStations.ToList();
            if (picks.Count == 0 || drops.Count == 0) return false;
            var random = new Random();
            return CreateTransportTask(picks[random.Next(picks.Count)].Id, drops[random.Next(drops.Count)].Id, random.Next(1, 4), engine);
        }
    }
}
