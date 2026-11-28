namespace WarehouseGridSimulation.Skia.UI.Presentation
{
    /// <summary>
    /// 定义业务呈现器发布模态通知的边界。
    /// </summary>
    public interface IUserNotificationSink
    {
        void Show(UiNotification notification);
    }
}
