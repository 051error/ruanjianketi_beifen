using WarehouseGridSimulation.Core.Geometry;

namespace WarehouseGridSimulation.Core.Traffic
{
    /// <summary>
    /// 分拣模式交通拓扑策略接口，定义等待区范围、定线引导与单向准入准出规范。
    /// </summary>
    public interface ISortingTopologyPolicy
    {
        bool IsInWaitingZone(GridPoint pt);

        GridPoint? GetNextFixedStepInWaitingZone(GridPoint current);

        GridPoint GetWaitingZoneEntry();

        GridPoint GetWaitingZoneExit();

        bool IsMoveAllowed(GridPoint from, GridPoint to);
    }
}
