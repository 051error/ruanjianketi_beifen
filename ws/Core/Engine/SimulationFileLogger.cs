using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using System.Threading;

namespace WarehouseGridSimulation.Core.Engine
{
    /// <summary>
    /// 异步无锁本地滚动日志持久化器 (SimulationFileLogger)。
    /// 将日志排入内存并发队列，由独立后台刷盘线程批量异步写入，彻底消除文件 I/O 阻塞主仿真引擎线程。
    /// </summary>
    public sealed class SimulationFileLogger : IDisposable
    {
        private const long MaxFileSizeBytes = 5L * 1024L * 1024L;
        private readonly string _logDirectory;
        private readonly string _logFilePath;
        private readonly ConcurrentQueue<string> _logQueue = new ConcurrentQueue<string>();
        private readonly AutoResetEvent _flushSignal = new AutoResetEvent(false);
        private readonly Thread _workerThread;
        private volatile bool _isRunning = true;
        private bool _isDisposed = false;

        public SimulationFileLogger(string logDirectory = null)
        {
            // Initializes the relative log storage location and background worker.
            // logDirectory: Optional directory that contains the simulation log file.
            _logDirectory = string.IsNullOrWhiteSpace(logDirectory)
                ? Path.Combine(AppContext.BaseDirectory, "logs")
                : logDirectory;
            _logFilePath = Path.Combine(_logDirectory, "simulation.log");

            _workerThread = new Thread(ProcessLogQueue)
            {
                Name = "SimulationFileLogger_Worker",
                IsBackground = true
            };
            _workerThread.Start();
        }

        public string LogFilePath => _logFilePath;

        public void Append(string simulationEntry)
        {
            // Appends one simulation event via non-blocking concurrent queue.
            if (string.IsNullOrWhiteSpace(simulationEntry) || !_isRunning) return;

            string wallClockPrefix = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss.fff", CultureInfo.InvariantCulture);
            _logQueue.Enqueue($"[{wallClockPrefix}] {simulationEntry}");
            _flushSignal.Set();
        }

        private void ProcessLogQueue()
        {
            var batch = new List<string>(128);

            while (_isRunning || !_logQueue.IsEmpty)
            {
                try
                {
                    if (_logQueue.IsEmpty && _isRunning)
                    {
                        _flushSignal.WaitOne(500);
                    }

                    batch.Clear();
                    while (_logQueue.TryDequeue(out var line) && batch.Count < 256)
                    {
                        batch.Add(line);
                    }

                    if (batch.Count > 0)
                    {
                        WriteBatchToFile(batch);
                    }
                }
                catch
                {
                    // File logging must never interrupt execution.
                }
            }
        }

        private void WriteBatchToFile(List<string> lines)
        {
            try
            {
                Directory.CreateDirectory(_logDirectory);
                RotateIfNeeded();
                File.AppendAllLines(_logFilePath, lines, Encoding.UTF8);
            }
            catch
            {
                // File logging must never affect simulation execution.
            }
        }

        private void RotateIfNeeded()
        {
            // Rotates the active file before appending when it reaches the configured size limit.
            if (!File.Exists(_logFilePath)) return;
            if (new FileInfo(_logFilePath).Length < MaxFileSizeBytes) return;

            string archiveName = $"simulation.{DateTime.Now:yyyyMMddHHmmssfff}.log";
            string archivePath = Path.Combine(_logDirectory, archiveName);
            File.Move(_logFilePath, archivePath);
        }

        public void Dispose()
        {
            if (_isDisposed) return;
            _isDisposed = true;
            _isRunning = false;
            _flushSignal.Set();
            try
            {
                if (_workerThread.IsAlive)
                {
                    _workerThread.Join(500);
                }
            }
            catch { }
            _flushSignal.Dispose();
        }
    }
}
