using System.Collections.Generic;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;

namespace WarehouseGridSimulation.Core.Traffic
{
    /// <summary>
    /// 死锁与拥堵自愈解算器接口。
    /// 支持即插即用的多级死锁与拥堵消解策略。
    /// </summary>
    public interface IDeadlockResolver
    {
        bool TryResolve(DeadlockDiagnosticReport report, SimulationEngine engine);

        bool TryResolveByGlobalReplanning(SimulationEngine engine);

        HashSet<GridPoint> GetImpassableGrids(SimulationEngine engine, int? excludeRobotId = null);

        HashSet<GridPoint> GetDynamicObstaclesForReplanning(SimulationEngine engine, int replanningRobotId, IEnumerable<int> coReplanningRobotIds = null);
    }
}
