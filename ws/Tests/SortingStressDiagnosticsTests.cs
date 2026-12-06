using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using WarehouseGridSimulation.Core.App;
using WarehouseGridSimulation.Core.Engine;
using WarehouseGridSimulation.Core.Geometry;
using WarehouseGridSimulation.Core.Planning;
using WarehouseGridSimulation.Skia.UI;
using WarehouseGridSimulation.Skia.UI.Presentation;

namespace WarehouseGridSimulation.Tests
{
    [TestClass]
    public class SortingStressDiagnosticsTests
    {
        [TestMethod]
        [TestCategory("Stress")]
        public void SortingMode_FiftyRobots_ThreeHundredSeconds_WritesDiagnosticReport()
        {
            // Runs a deterministic 50-robot sorting workload and records collision diagnostics.
            const int totalTicks = 3000;
            var events = new List<string>();
            var overshoots = new List<string>();
            var collisions = new List<string>();
            var navigationResults = new List<RobotPathPlanningCompletedEvent>();
            var maxPlanningQueueDepth = 0;
            var stuckSamples = new Dictionary<int, int>();
            string directory = Path.Combine(Path.GetTempPath(), "warehouse_sorting_stress", Guid.NewGuid().ToString("N"));
            string reportPath = Path.Combine(directory, "sorting-300s-diagnostic.log");
            Directory.CreateDirectory(directory);

            try
            {
                var app = new SimulationApp();
                app.SetBackgroundWorkerEnabled(false);
                var view = new TestView();
                using var presenter = new MultiRobotPresenter(app, view, new TestNotifications()) { Mode = SimulationMode.Sorting };
                app.LogEmitted += entry => events.Add(entry);
                app.RobotPathPlanningCompleted += completed => navigationResults.Add(completed);
                app.Engine.CollisionOccurred += collision => collisions.Add(collision.ToString());

                presenter.GenerateRandomRobots(50);
                presenter.HandleStartSortingNavigation(MultiAgentPlannerRegistry.Default, new MultiAgentPlanOptions());

                for (int tick = 0; tick < totalTicks; tick++)
                {
                    app.Step(); presenter.UpdateTickState(); var tickSnapshot = app.CurrentSnapshot; maxPlanningQueueDepth = Math.Max(maxPlanningQueueDepth, RcsPlanningDispatcher.Default.PendingQueueCount); foreach (var robot in tickSnapshot.Robots.Where(r => r.HasCargo && r.SortingStage == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.MovingToDrop && (!r.HasPath || r.IsPathCompleted))) { stuckSamples[robot.Id] = stuckSamples.TryGetValue(robot.Id, out var samples) ? samples + 1 : 1; } foreach (var robot in tickSnapshot.Robots.Where(r => r.CurrentPath.Count > 1 && r.CurrentTargetIndex == r.CurrentPath.Count - 1)) { var previous = robot.CurrentPath[^2]; var target = robot.CurrentPath[^1]; float dx = target.X - previous.X; float dy = target.Y - previous.Y; float length = (float)Math.Sqrt(dx * dx + dy * dy); float centerX = (target.X + 0.5f) * app.CurrentMap.CellSizeMeters; float centerY = (target.Y + 0.5f) * app.CurrentMap.CellSizeMeters; float projection = ((centerX - robot.Position.X) * dx + (centerY - robot.Position.Y) * dy) / length; if (projection < -0.02f) overshoots.Add($"t={tickSnapshot.SimulationTime:F1}; robot={robot.Id}; target={target}; grid={robot.GridPosition}; projection={projection:F3}; speed={robot.LinearVelocity:F3}; targetIndex={robot.CurrentTargetIndex}; authorizedIndex={robot.AuthorizedIndex}; position=({robot.Position.X:F3},{robot.Position.Y:F3})"); }
                }

                var snapshot = app.CurrentSnapshot;
                var sortingTasks = app.Engine.SortingTaskManager.GetSnapshots();
                var report = new StringBuilder();
                report.AppendLine("WarehouseMap0 sorting stress diagnostic");
                report.AppendLine("robots=" + snapshot.Robots.Count);
                report.AppendLine("simulationSeconds=" + snapshot.SimulationTime.ToString("F1"));
                report.AppendLine("collisions=" + snapshot.TotalCollisionCount);
                report.AppendLine("sortingTotal=" + sortingTasks.Count);
                report.AppendLine("sortingPending=" + sortingTasks.Count(t => t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.Pending));
                report.AppendLine("sortingMovingToWait=" + sortingTasks.Count(t => t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.MovingToWait));
                report.AppendLine("sortingMovingToPick=" + sortingTasks.Count(t => t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.MovingToPick));
                report.AppendLine("sortingLoading=" + sortingTasks.Count(t => t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.Loading));
                report.AppendLine("sortingMovingToDrop=" + sortingTasks.Count(t => t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.MovingToDrop));
                report.AppendLine("sortingUnloading=" + sortingTasks.Count(t => t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.Unloading));
                report.AppendLine("sortingCompleted=" + sortingTasks.Count(t => t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.Completed));
                report.AppendLine("sortingFailed=" + sortingTasks.Count(t => t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.Failed));
                report.AppendLine("dangerousFinalOvershoots=" + overshoots.Count);
                report.AppendLine("planningQueueMaxDepth=" + maxPlanningQueueDepth);
                report.AppendLine("navigationRequests=" + navigationResults.Count);
                report.AppendLine("deliveryRequests=" + navigationResults.Count(item => item.Intent == NavigationIntent.MoveToDrop));
                report.AppendLine("deliverySuccesses=" + navigationResults.Count(item => item.Intent == NavigationIntent.MoveToDrop && item.Success));
                report.AppendLine("returnRequests=" + navigationResults.Count(item => item.Intent == NavigationIntent.ReturnToWaiting));
                report.AppendLine("returnSuccesses=" + navigationResults.Count(item => item.Intent == NavigationIntent.ReturnToWaiting && item.Success));
                foreach (var failure in navigationResults.Where(item => !item.Success).GroupBy(item => item.FailureKind).OrderBy(group => group.Key)) report.AppendLine("navigationFailure_" + failure.Key + "=" + failure.Count());
                report.AppendLine("stuckDeliveryRobotSamples=" + string.Join(",", stuckSamples.OrderBy(pair => pair.Key).Select(pair => $"{pair.Key}:{pair.Value}")));
                report.AppendLine("navigationResults:");
                foreach (var result in navigationResults.TakeLast(100)) report.AppendLine($"intent={result.Intent}; robot={result.RobotId}; target={result.Target}; success={result.Success}; failureKind={result.FailureKind}; reason={result.FailureReason}");
                report.AppendLine("overshoots:");
                foreach (var entry in overshoots.TakeLast(200)) report.AppendLine(entry);
                report.AppendLine("collisions:");
                foreach (var entry in collisions) report.AppendLine(entry);
                report.AppendLine("events:");
                foreach (var entry in events.Where(e => e.Contains("分拣任务派发") || e.Contains("分拣派发等待") || e.Contains("完成上货") || e.Contains("完成卸货") || e.Contains("碰撞") || e.Contains("交通授权") || e.Contains("返航") || e.Contains("死锁")).TakeLast(200)) report.AppendLine(entry);
                File.WriteAllText(reportPath, report.ToString());

                Assert.IsTrue(File.Exists(reportPath), "压力测试必须生成诊断报告");
                Assert.AreEqual(50, snapshot.Robots.Count, "压力测试必须维持 50 台机器人");
                Assert.IsTrue(snapshot.SimulationTime >= 300f, "压力测试必须完整推进 300 秒仿真时间");
                Assert.AreEqual(sortingTasks.Count, sortingTasks.Count(t => t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.Pending || t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.MovingToWait || t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.MovingToPick || t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.Loading || t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.MovingToDrop || t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.Unloading || t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.Completed || t.Status == WarehouseGridSimulation.Core.Tasks.SortingTaskStatus.Failed), "每个分拣任务必须属于且仅属于一个生命周期状态");
            }
            finally
            {
                TestContext?.WriteLine("sorting diagnostic: " + reportPath);
            }
        }

        private sealed class TestView : IMultiRobotView
        {
            public void ShowStatus(UiStatus status) { }
        }

        private sealed class TestNotifications : IUserNotificationSink
        {
            public void Show(UiNotification notification) { }
        }

        public TestContext TestContext { get; set; }
    }
}
