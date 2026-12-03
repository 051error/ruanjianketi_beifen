using System;
using System.Diagnostics;
using System.IO;

namespace WarehouseGridSimulation.MapEditor
{
    /// <summary>
    /// 地图文件夹路径解析与管理工具。
    /// </summary>
    public static class MapPathHelper
    {
        public static string ResolveMapsDirectory()
        {
            // 自动探查并返回固定的 maps 地图目录绝对路径。
            string baseDir = AppDomain.CurrentDomain.BaseDirectory;
            var current = new DirectoryInfo(baseDir);

            for (int i = 0; i < 10 && current != null; i++)
            {
                string candidateWs = Path.Combine(current.FullName, "ws", "Skiasharp", "maps");
                if (Directory.Exists(candidateWs))
                {
                    return Path.GetFullPath(candidateWs);
                }

                string candidateDirect = Path.Combine(current.FullName, "Skiasharp", "maps");
                if (Directory.Exists(candidateDirect))
                {
                    return Path.GetFullPath(candidateDirect);
                }

                current = current.Parent;
            }

            // 回退方案：在基准目录下使用或创建 maps 目录
            string fallback = Path.Combine(baseDir, "maps");
            if (!Directory.Exists(fallback))
            {
                Directory.CreateDirectory(fallback);
            }
            return Path.GetFullPath(fallback);
        }

        public static void OpenMapsFolderInExplorer(string folderPath)
        {
            // 打开系统的文件资源管理器并定位到地图目录。
            // folderPath: 待打开的文件夹绝对路径。
            if (string.IsNullOrWhiteSpace(folderPath) || !Directory.Exists(folderPath)) return;

            Process.Start(new ProcessStartInfo
            {
                FileName = folderPath,
                UseShellExecute = true
            });
        }
    }
}
