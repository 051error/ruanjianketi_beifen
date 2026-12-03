using System;
using System.Collections.Generic;

namespace WarehouseGridSimulation.Core.Traffic
{
    /// <summary>
    /// 工位独占锁管理器，负责维护仓储站点与机器人的业务级单车独占映射。
    /// </summary>
    public class StationOccupancyLockManager
    {
        private readonly object _sync = new object();
        private readonly Dictionary<int, int> _stationToRobotLocks = new Dictionary<int, int>();

        public bool TryAcquireLock(int stationId, int robotId)
        {
            // 尝试为指定机器人独占锁定工位。
            // stationId: 工位站点全局标识编号; robotId: 申请持有锁的机器人全局标识编号。
            lock (_sync)
            {
                if (_stationToRobotLocks.TryGetValue(stationId, out int holder))
                {
                    return holder == robotId;
                }
                _stationToRobotLocks[stationId] = robotId;
                return true;
            }
        }

        public bool ReleaseLock(int stationId, int robotId)
        {
            // 在当前机器人持有工位锁时释放该工位。
            lock (_sync)
            {
                if (_stationToRobotLocks.TryGetValue(stationId, out int holder) && holder == robotId)
                {
                    _stationToRobotLocks.Remove(stationId);
                    return true;
                }
                return false;
            }
        }

        public int? GetHoldingRobotId(int stationId)
        {
            // 查询当前独占持有该工位的机器人编号。
            lock (_sync)
            {
                if (_stationToRobotLocks.TryGetValue(stationId, out int holder))
                {
                    return holder;
                }
                return null;
            }
        }

        public bool IsStationLocked(int stationId)
        {
            // 查询指定工位是否处于被独占锁定状态。
            lock (_sync)
            {
                return _stationToRobotLocks.ContainsKey(stationId);
            }
        }

        public void ReleaseAllLocksForRobot(int robotId)
        {
            // 清理指定机器人持有的所有工位独占锁。
            lock (_sync)
            {
                var keysToRemove = new List<int>();
                foreach (var kvp in _stationToRobotLocks)
                {
                    if (kvp.Value == robotId)
                    {
                        keysToRemove.Add(kvp.Key);
                    }
                }
                foreach (var key in keysToRemove)
                {
                    _stationToRobotLocks.Remove(key);
                }
            }
        }

        public void Clear()
        {
            // 清空所有工位的独占锁定记录。
            lock (_sync)
            {
                _stationToRobotLocks.Clear();
            }
        }
    }
}
