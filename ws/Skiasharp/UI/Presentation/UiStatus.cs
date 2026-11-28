namespace WarehouseGridSimulation.Skia.UI.Presentation
{
    /// <summary>
    /// 表示界面状态文本的语义色调。
    /// </summary>
    public enum UiStatusTone
    {
        Neutral = 0,
        Info = 1,
        Success = 2,
        Warning = 3,
        Error = 4
    }

    /// <summary>
    /// 表示由呈现器发布的界面状态信息。
    /// </summary>
    public readonly record struct UiStatus(string Text, UiStatusTone Tone);
}
