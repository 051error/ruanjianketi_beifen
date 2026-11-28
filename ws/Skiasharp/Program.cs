using System;
using System.Windows.Forms;
using WarehouseGridSimulation.Skia.Forms;

namespace WarehouseGridSimulation.Skia
{
    /// <summary>
    /// 包含 SkiaSharp 仓储多智能体仿真程序的入口点。
    /// </summary>
    internal static class Program
    {
        [STAThread]
        private static void Main()
        {
            // 初始化 Windows 控件视觉样式并启动主仿真窗体
            // 启用 Windows 控件的视觉样式。
            Application.EnableVisualStyles();
            // 禁用旧版文本呈现方式，使用与当前控件兼容的默认设置。
            Application.SetCompatibleTextRenderingDefault(false);
            // 让 WinForms 将未处理异常转交给 ThreadException 事件处理。
            Application.SetUnhandledExceptionMode(UnhandledExceptionMode.CatchException);
            // 捕获 UI 线程异常，并将异常信息输出到调试窗口。
            Application.ThreadException += (s, e) =>
            {
                System.Diagnostics.Debug.WriteLine($"[UI线程异常捕获] {e.Exception.Message}");
            };
            // 捕获应用程序域中其他线程的未处理异常，并输出完整异常对象。
            AppDomain.CurrentDomain.UnhandledException += (s, e) =>
            {
                System.Diagnostics.Debug.WriteLine($"[全局未处理异常] {e.ExceptionObject}");
            };
            Application.Run(new MainForm());
        }
    }
}
