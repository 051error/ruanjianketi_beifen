using System;
using System.Windows.Forms;

namespace WarehouseGridSimulation.MapEditor
{
    /// <summary>
    /// 仓储网格地图编辑器应用程序入口。
    /// </summary>
    internal static class Program
    {
        [STAThread]
        private static void Main()
        {
            // 配置高 DPI 缩放、全局异常捕获并启动地图编辑器主窗体。
            Application.SetUnhandledExceptionMode(UnhandledExceptionMode.CatchException);
            Application.ThreadException += (s, e) =>
            {
                MessageBox.Show($"程序发生未处理异常:\n{e.Exception.Message}\n\n堆栈:\n{e.Exception.StackTrace}", "编辑器错误", MessageBoxButtons.OK, MessageBoxIcon.Error);
            };
            AppDomain.CurrentDomain.UnhandledException += (s, e) =>
            {
                if (e.ExceptionObject is Exception ex)
                {
                    MessageBox.Show($"程序发生严重异常:\n{ex.Message}\n\n堆栈:\n{ex.StackTrace}", "严重错误", MessageBoxButtons.OK, MessageBoxIcon.Error);
                }
            };

            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new MainForm());
        }
    }
}
