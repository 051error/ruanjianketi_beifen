using System;
using System.Threading;
using System.Windows.Forms;
using WarehouseGridSimulation.Skia.Forms;

namespace WarehouseGridSimulation.Skia
{
    /// <summary>
    /// 包含 SkiaSharp 仓储多智能体仿真程序的入口点。
    /// </summary>
    internal static class Program
    {
        private const string AppMutexName = "Global\\WarehouseGridSimulation_SkiaSharp_SingleInstanceMutex";

        [STAThread]
        private static void Main()
        {
            // 单实例互斥体保护：防止用户重复启动多个仿真窗口造成界面重叠堆积
            using var mutex = new Mutex(true, AppMutexName, out bool createdNew);
            if (!createdNew)
            {
                MessageBox.Show(
                    "仓储多机器人 RCS 调度仿真系统已经在运行中，请勿重复启动多个窗口！",
                    "提示 - 程序已在运行",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Information);
                return;
            }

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

            try
            {
                Application.Run(new MainForm());
            }
            finally
            {
                Environment.Exit(0);
            }
        }
    }
}
