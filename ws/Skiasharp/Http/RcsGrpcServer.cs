using System;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.Server.Kestrel.Core;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.Hosting;
using Microsoft.Extensions.Logging;
using WarehouseGridSimulation.Core.App;

namespace WarehouseGridSimulation.Skia.Http
{
    /// <summary>
    /// RCS 专用 gRPC 服务端宿主。
    /// 基于 Kestrel 纯文本 HTTP/2 协议，默认监听 5003 端口。
    /// </summary>
    public sealed class RcsGrpcServer : IDisposable
    {
        private readonly SimulationApp _app;
        private readonly int _port;
        private IHost _host;
        private bool _isDisposed;

        public int Port => _port;
        public bool IsRunning => _host != null;

        public RcsGrpcServer(SimulationApp app, int port = 5003)
        {
            _app = app ?? throw new ArgumentNullException(nameof(app));
            _port = port > 0 ? port : 5003;
        }

        public async Task StartAsync(CancellationToken cancellationToken = default)
        {
            if (_host != null) return;

            var builder = WebApplication.CreateBuilder();

            builder.Logging.ClearProviders();
            builder.Logging.AddConsole().SetMinimumLevel(LogLevel.Warning);

            builder.WebHost.ConfigureKestrel(options =>
            {
                options.ListenLocalhost(_port, listenOptions =>
                {
                    // gRPC 要求 HTTP/2 协议支持
                    listenOptions.Protocols = HttpProtocols.Http2;
                });
            });

            builder.Services.AddGrpc();
            builder.Services.AddSingleton(_app);

            var webApp = builder.Build();
            webApp.MapGrpcService<RobotMonitoringGrpcService>();

            _host = webApp;
            await _host.StartAsync(cancellationToken).ConfigureAwait(false);
            _app.Engine?.Log($"[RCS gRPC 服务] 已在 http://localhost:{_port} 启动监听 (HTTP/2 Protobuf)");
        }

        public async Task StopAsync(CancellationToken cancellationToken = default)
        {
            if (_host == null) return;
            try
            {
                await _host.StopAsync(cancellationToken).ConfigureAwait(false);
            }
            finally
            {
                _host.Dispose();
                _host = null;
            }
        }

        public void Dispose()
        {
            if (_isDisposed) return;
            _isDisposed = true;
            try
            {
                _host?.StopAsync(TimeSpan.FromSeconds(2)).GetAwaiter().GetResult();
            }
            catch { }
            finally
            {
                _host?.Dispose();
                _host = null;
            }
        }
    }
}
