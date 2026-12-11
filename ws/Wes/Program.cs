using System;
using System.Collections.Generic;
using System.Linq;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Http;
using Microsoft.Extensions.Configuration;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.Hosting;
using WarehouseGridSimulation.Wes.Models;
using WarehouseGridSimulation.Wes.Services;
using WarehouseGridSimulation.Wes.Services.Grpc;
using WarehouseGridSimulation.Wes.Services.Sockets;

namespace WarehouseGridSimulation.Wes
{
    public class Program
    {
        public static void Main(string[] args)
        {
            var builder = WebApplication.CreateBuilder(args);

            // 注册 WES 核心服务
            builder.Services.AddSingleton<IWesTaskRepository, InMemoryWesTaskRepository>();

            // 注册三类 RCS 通信客户端：HTTP (5000), TCP (5001), UDP (5002)
            string rcsBaseUrl = builder.Configuration.GetValue<string>("Rcs:BaseUrl") ?? "http://localhost:5000";
            int timeoutSeconds = builder.Configuration.GetValue<int>("Rcs:TimeoutSeconds", 5);

            builder.Services.AddHttpClient<HttpRcsTaskClient>(client =>
            {
                client.BaseAddress = new Uri(rcsBaseUrl.TrimEnd('/') + "/");
                client.Timeout = TimeSpan.FromSeconds(Math.Max(1, timeoutSeconds));
            });

            builder.Services.AddSingleton<TcpRcsTaskClient>();
            builder.Services.AddSingleton<UdpRcsTaskClient>();

            // 注册支持运行时动态切换的协议路由器
            string defaultProto = builder.Configuration.GetValue<string>("Rcs:DefaultProtocol") ?? "Http";
            builder.Services.AddSingleton<WarehouseGridSimulation.Wes.Services.Sockets.ProtocolRoutingRcsClient>(sp =>
            {
                var http = sp.GetRequiredService<HttpRcsTaskClient>();
                var tcp = sp.GetRequiredService<TcpRcsTaskClient>();
                var udp = sp.GetRequiredService<UdpRcsTaskClient>();
                return new WarehouseGridSimulation.Wes.Services.Sockets.ProtocolRoutingRcsClient(http, tcp, udp, defaultProto);
            });
            builder.Services.AddSingleton<WarehouseGridSimulation.Wes.Services.Sockets.IProtocolRoutingRcsClient>(sp => sp.GetRequiredService<WarehouseGridSimulation.Wes.Services.Sockets.ProtocolRoutingRcsClient>());
            builder.Services.AddSingleton<IRcsTaskClient>(sp => sp.GetRequiredService<WarehouseGridSimulation.Wes.Services.Sockets.ProtocolRoutingRcsClient>());

            builder.Services.AddSingleton<IGrpcRobotMonitorClient, GrpcRobotMonitorClient>();

            builder.Services.AddScoped<IWesTaskService, WesTaskService>();

            // 注册持续任务派发服务
            builder.Services.AddSingleton<ContinuousDispatchService>();
            builder.Services.AddSingleton<IContinuousDispatchService>(sp => sp.GetRequiredService<ContinuousDispatchService>());
            builder.Services.AddHostedService(sp => sp.GetRequiredService<ContinuousDispatchService>());

            // 注册后台状态轮询托管服务
            builder.Services.AddHostedService<TaskStatusPollingService>();

            var app = builder.Build();

            // 静态文件与 SPA 界面支持
            app.UseDefaultFiles();
            app.UseStaticFiles();

            // 协议切换与状态 API
            app.MapGet("/api/protocol", (WarehouseGridSimulation.Wes.Services.Sockets.IProtocolRoutingRcsClient protoClient) =>
            {
                return Results.Ok(new
                {
                    protocol = protoClient.ActiveProtocol.ToString(),
                    protocolName = protoClient.ActiveProtocolName,
                    port = protoClient.ActivePort,
                    available = new[] { "Http", "Tcp", "Udp" }
                });
            });

            app.MapPost("/api/protocol", (string type, WarehouseGridSimulation.Wes.Services.Sockets.IProtocolRoutingRcsClient protoClient) =>
            {
                if (Enum.TryParse<WarehouseGridSimulation.Wes.Services.Sockets.RcsProtocolType>(type, true, out var parsed))
                {
                    protoClient.ActiveProtocol = parsed;
                    return Results.Ok(new
                    {
                        success = true,
                        protocol = protoClient.ActiveProtocol.ToString(),
                        protocolName = protoClient.ActiveProtocolName,
                        port = protoClient.ActivePort
                    });
                }
                return Results.BadRequest(new { error = $"不支持的协议类型: {type}，支持: Http, Tcp, Udp" });
            });

            // 持续派发控制 API
            app.MapGet("/api/dispatch/continuous/status", (IContinuousDispatchService dispatchService) =>
            {
                return Results.Ok(dispatchService.GetStatus());
            });

            app.MapPost("/api/dispatch/continuous/start", (double? interval, IContinuousDispatchService dispatchService) =>
            {
                double intervalSec = interval.GetValueOrDefault(3.0);
                bool started = dispatchService.Start(intervalSec);
                return Results.Ok(new { success = started, isRunning = dispatchService.IsRunning, interval = dispatchService.IntervalSeconds });
            });

            app.MapPost("/api/dispatch/continuous/stop", (IContinuousDispatchService dispatchService) =>
            {
                dispatchService.Stop();
                return Results.Ok(new { success = true, isRunning = false, dispatchedCount = dispatchService.DispatchedCount });
            });

            int maxOnlineRobots = 0;
            object metricsLock = new object();

            // API 路由: 机器人与全系统实时监控指标 (优先采用与业务一致的 HTTP/5000 端口通信，gRPC 保底双轨容错)
            app.MapGet("/api/robots", async (IRcsTaskClient rcsClient, IGrpcRobotMonitorClient grpcClient, IWesTaskRepository taskRepo) =>
            {
                var result = await rcsClient.GetRobotStatusListAsync();
                if ((result == null || !result.Success) && grpcClient != null)
                {
                    try
                    {
                        var grpcResult = await grpcClient.GetRobotStatusListAsync();
                        if (grpcResult != null && grpcResult.Success)
                        {
                            result = grpcResult;
                        }
                    }
                    catch { }
                }

                int currentOnline = 0;
                if (result?.Success == true)
                {
                    if (result.Robots != null && result.Robots.Count > 0)
                    {
                        currentOnline = result.Robots.Count(r => !r.IsInWaitingZone);
                    }
                    else
                    {
                        currentOnline = result.OnlineRobotsCount;
                    }
                }
                lock (metricsLock)
                {
                    if (currentOnline > maxOnlineRobots)
                    {
                        maxOnlineRobots = currentOnline;
                    }
                }

                var allTasks = taskRepo.GetAll();
                var arrivedTasks = allTasks.Where(t => t.ArrivedAtPickAt.HasValue).ToList();
                double avgWaitSeconds = arrivedTasks.Count > 0
                    ? arrivedTasks.Average(t => (t.ArrivedAtPickAt.Value - t.CreatedAt).TotalSeconds)
                    : 0.0;

                return Results.Ok(new
                {
                    success = result?.Success ?? false,
                    errorMessage = result?.ErrorMessage,
                    totalCount = result?.TotalCount ?? 0,
                    activeMode = result?.ActiveMode,
                    timestampMs = result?.TimestampMs ?? 0,
                    robots = result?.Robots ?? (IReadOnlyList<WarehouseGridSimulation.Wes.Services.Grpc.WesRobotMonitoringDto>)Array.Empty<WarehouseGridSimulation.Wes.Services.Grpc.WesRobotMonitoringDto>(),

                    // RCS 实时状态监控指标
                    simulationTime = result?.SimulationTime ?? 0f,
                    completedTasksCount = result?.CompletedTasksCount ?? 0,
                    taskEfficiencyPerMinute = result?.TaskEfficiencyPerMinute ?? 0f,
                    averageRobotWaitSeconds = result?.AverageRobotWaitSeconds ?? 0f,
                    totalCollisionCount = result?.TotalCollisionCount ?? 0,

                    // WES 统计指标
                    currentOnlineRobots = currentOnline,
                    maxOnlineRobots = maxOnlineRobots,
                    averageTaskWaitDurationSeconds = avgWaitSeconds,
                    arrivedTaskCount = arrivedTasks.Count
                });
            });

            app.MapGet("/api/system/status", async (IRcsTaskClient rcsClient, IGrpcRobotMonitorClient grpcClient, IWesTaskRepository taskRepo) =>
            {
                var result = await rcsClient.GetRobotStatusListAsync();
                if ((result == null || !result.Success) && grpcClient != null)
                {
                    try
                    {
                        var grpcResult = await grpcClient.GetRobotStatusListAsync();
                        if (grpcResult != null && grpcResult.Success)
                        {
                            result = grpcResult;
                        }
                    }
                    catch { }
                }

                int currentOnline = 0;
                if (result?.Success == true)
                {
                    if (result.Robots != null && result.Robots.Count > 0)
                    {
                        currentOnline = result.Robots.Count(r => !r.IsInWaitingZone);
                    }
                    else
                    {
                        currentOnline = result.OnlineRobotsCount;
                    }
                }
                lock (metricsLock)
                {
                    if (currentOnline > maxOnlineRobots)
                    {
                        maxOnlineRobots = currentOnline;
                    }
                }

                var allTasks = taskRepo.GetAll();
                var arrivedTasks = allTasks.Where(t => t.ArrivedAtPickAt.HasValue).ToList();
                double avgWaitSeconds = arrivedTasks.Count > 0
                    ? arrivedTasks.Average(t => (t.ArrivedAtPickAt.Value - t.CreatedAt).TotalSeconds)
                    : 0.0;

                return Results.Ok(new
                {
                    success = result?.Success ?? false,
                    activeMode = result?.ActiveMode,
                    simulationTime = result?.SimulationTime ?? 0f,
                    completedTasksCount = result?.CompletedTasksCount ?? 0,
                    taskEfficiencyPerMinute = result?.TaskEfficiencyPerMinute ?? 0f,
                    averageRobotWaitSeconds = result?.AverageRobotWaitSeconds ?? 0f,
                    totalCollisionCount = result?.TotalCollisionCount ?? 0,
                    currentOnlineRobots = currentOnline,
                    maxOnlineRobots = maxOnlineRobots,
                    averageTaskWaitDurationSeconds = avgWaitSeconds,
                    arrivedTaskCount = arrivedTasks.Count
                });
            });

            app.MapGet("/api/stations", async (IRcsTaskClient rcsClient) =>
            {
                var stations = await rcsClient.GetStationsAsync();
                return Results.Ok(stations);
            });

            app.MapGet("/api/tasks", (IWesTaskService service) =>
            {
                var tasks = service.GetAllTasks().Select(WesTaskDto.FromEntity).ToList();
                return Results.Ok(tasks);
            });

            app.MapGet("/api/tasks/{taskId}", (string taskId, IWesTaskService service) =>
            {
                var task = service.GetTask(taskId);
                return task != null ? Results.Ok(WesTaskDto.FromEntity(task)) : Results.NotFound(new { message = $"任务 '{taskId}' 不存在" });
            });

            app.MapPost("/api/tasks/clear-completed", (IWesTaskService service) =>
            {
                int count = service.ClearCompletedTasks();
                return Results.Ok(new { success = true, clearedCount = count });
            });

            app.MapDelete("/api/tasks/completed", (IWesTaskService service) =>
            {
                int count = service.ClearCompletedTasks();
                return Results.Ok(new { success = true, clearedCount = count });
            });

            app.MapPost("/api/tasks", async (CreateTaskRequest request, IWesTaskService service) =>
            {
                var result = await service.CreateTaskAsync(request);
                if (result.Success)
                {
                    return Results.Ok(WesTaskDto.FromEntity(result.Task));
                }

                if (result.IsConflict)
                {
                    return Results.Conflict(new { error = result.ErrorMessage });
                }

                return Results.BadRequest(new { error = result.ErrorMessage });
            });

            // 启动应用并监听指定端口 (默认 http://localhost:5100，避免与 RCS 占用的 5000 端口冲突)
            string listenUrl = builder.Configuration.GetValue<string>("Urls") ?? "http://localhost:5100";
            app.Run(listenUrl);
        }
    }
}
