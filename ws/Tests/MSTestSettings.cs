using System;
using System.IO;
using System.Linq;
using Microsoft.VisualStudio.TestTools.UnitTesting;

[assembly: Parallelize(Scope = ExecutionScope.MethodLevel)]

namespace WarehouseGridSimulation.Tests
{
    [TestClass]
    public class TestAssemblySetup
    {
        private const int MaxRetainedTestRecords = 5;

        [AssemblyInitialize]
        public static void Initialize(TestContext context)
        {
            // 在测试程序集运行前自动清理历史测试记录，仅保留最近五次记录。
            // context: 测试执行上下文对象；testResultsPath: 定位到的测试结果存储目录路径。
            CleanupTestResults();
        }

        public static void CleanupTestResults()
        {
            // 扫描并清理测试结果目录中的历史记录，仅保留最新的指定数量。
            // baseDir: 运行基目录；dir: 目录信息对象；candidate: 候选测试结果目录路径；candidateInWs: 备选工作区测试结果目录路径；dirInfo: 目标测试结果目录信息；items: 所有文件系统项目列表；toDelete: 超出保留上限待删除的项目列表。
            try
            {
                string baseDir = AppDomain.CurrentDomain.BaseDirectory;
                var dir = new DirectoryInfo(baseDir);
                string testResultsPath = null;

                for (int i = 0; i < 10 && dir != null; i++)
                {
                    string candidate = Path.Combine(dir.FullName, "TestResults");
                    if (Directory.Exists(candidate))
                    {
                        testResultsPath = candidate;
                        break;
                    }
                    string candidateInWs = Path.Combine(dir.FullName, "ws", "Tests", "TestResults");
                    if (Directory.Exists(candidateInWs))
                    {
                        testResultsPath = candidateInWs;
                        break;
                    }
                    dir = dir.Parent;
                }

                if (string.IsNullOrEmpty(testResultsPath) || !Directory.Exists(testResultsPath))
                {
                    return;
                }

                var dirInfo = new DirectoryInfo(testResultsPath);
                var items = dirInfo.GetFileSystemInfos()
                    .OrderByDescending(f => f.LastWriteTimeUtc)
                    .ToList();

                if (items.Count <= MaxRetainedTestRecords)
                {
                    return;
                }

                var toDelete = items.Skip(MaxRetainedTestRecords);
                foreach (var item in toDelete)
                {
                    try
                    {
                        if (item is DirectoryInfo d)
                        {
                            d.Delete(true);
                        }
                        else
                        {
                            item.Delete();
                        }
                    }
                    catch
                    {
                        // 忽略由于正在写入或被测试进程占用的项目
                    }
                }
            }
            catch
            {
                // 清理异常不应阻断测试正常执行
            }
        }
    }
}

