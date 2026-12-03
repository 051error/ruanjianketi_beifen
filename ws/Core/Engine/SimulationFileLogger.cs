using System;
using System.Globalization;
using System.IO;

namespace WarehouseGridSimulation.Core.Engine
{
    /// <summary>
    /// Persists simulation events to a rotating local log file.
    /// </summary>
    public sealed class SimulationFileLogger
    {
        private const long MaxFileSizeBytes = 5L * 1024L * 1024L;
        private readonly object _sync = new object();
        private readonly string _logDirectory;
        private readonly string _logFilePath;

        public SimulationFileLogger(string logDirectory = null)
        {
            // Initializes the relative log storage location.
            // logDirectory: Optional directory that contains the simulation log file.
            _logDirectory = string.IsNullOrWhiteSpace(logDirectory)
                ? Path.Combine(AppContext.BaseDirectory, "logs")
                : logDirectory;
            _logFilePath = Path.Combine(_logDirectory, "simulation.log");
        }

        public string LogFilePath => _logFilePath;

        public void Append(string simulationEntry)
        {
            // Appends one simulation event without allowing file I/O failures to interrupt the engine.
            // simulationEntry: Existing engine event text with its simulation-time prefix.
            if (string.IsNullOrWhiteSpace(simulationEntry)) return;

            lock (_sync)
            {
                try
                {
                    Directory.CreateDirectory(_logDirectory);
                    RotateIfNeeded();
                    string wallClockPrefix = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss.fff", CultureInfo.InvariantCulture);
                    File.AppendAllText(_logFilePath, $"[{wallClockPrefix}] {simulationEntry}{Environment.NewLine}");
                }
                catch
                {
                    // File logging must never affect simulation execution.
                }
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
    }
}
