using System;
using System.Collections.Generic;
using WarehouseGridSimulation.Core.Geometry;

namespace WarehouseGridSimulation.Core.Planning
{
    public enum NavigationIntent
    {
        Normal,
        MoveToPick,
        MoveToDrop,
        ReturnToWaiting
    }

    public sealed class NavigationConstraint
    {
        private readonly HashSet<GridPoint> _forbiddenGrids;

        public NavigationIntent Intent { get; }
        public IReadOnlyCollection<GridPoint> ForbiddenGrids => _forbiddenGrids;

        public NavigationConstraint(NavigationIntent intent, IEnumerable<GridPoint> forbiddenGrids = null)
        {
            // Creates an immutable navigation intent with its forbidden grids.
            // intent: Business purpose of the active navigation session; forbiddenGrids: Grids the session must not enter.
            Intent = intent;
            _forbiddenGrids = forbiddenGrids == null
                ? new HashSet<GridPoint>()
                : new HashSet<GridPoint>(forbiddenGrids);
        }

        public bool IsForbidden(GridPoint grid)
        {
            // Checks whether the active navigation session forbids entering a grid.
            // grid: Candidate grid for path planning or traffic authorization.
            return _forbiddenGrids.Contains(grid);
        }
    }
}
