namespace WarehouseGridSimulation.Skia.UI.Presentation
{
    /// <summary>
    /// 表示界面通知的严重级别。
    /// </summary>
    public enum UiNotificationSeverity
    {
        Information = 0,
        Warning = 1
    }

    /// <summary>
    /// 表示由呈现器发布的模态通知内容。
    /// </summary>
    public readonly record struct UiNotification(string Message, string Title, UiNotificationSeverity Severity);
}
