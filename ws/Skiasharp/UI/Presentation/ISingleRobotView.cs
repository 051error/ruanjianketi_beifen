namespace WarehouseGridSimulation.Skia.UI.Presentation
{
    /// <summary>
    /// 定义单机呈现器所需的界面状态输出。
    /// </summary>
    public interface ISingleRobotView
    {
        void ShowStatus(UiStatus status);
        void SetNavigationControlsEnabled(bool startNavigationEnabled, bool algorithmSelectionEnabled);
    }
}
