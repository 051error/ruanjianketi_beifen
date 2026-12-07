using System;
using System.Linq;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Http;
using Microsoft.Extensions.Configuration;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.Hosting;
using WarehouseGridSimulation.Wes.Models;
using WarehouseGridSimulation.Wes.Services;

namespace WarehouseGridSimulation.Wes
{
    public class Program
    {
        public static void Main(string[] args)
        {
            var builder = WebApplication.CreateBuilder(args);

            // 注册 WES 核心服务
            builder.Services.AddSingleton<IWesTaskRepository, InMemoryWesTaskRepository>();

            // RCS 客户端注册：支持 Mock 与真实 HTTP 客户端灵活切换
            bool useMock = builder.Configuration.GetValue<bool>("Rcs:UseMock", false);
            if (useMock)
            {
                builder.Services.AddSingleton<IRcsTaskClient, MockRcsTaskClient>();
            }
            else
            {
                string rcsBaseUrl = builder.Configuration.GetValue<string>("Rcs:BaseUrl") ?? "http://localhost:5000";
                int timeoutSeconds = builder.Configuration.GetValue<int>("Rcs:TimeoutSeconds", 5);

                builder.Services.AddHttpClient<IRcsTaskClient, HttpRcsTaskClient>(client =>
                {
                    client.BaseAddress = new Uri(rcsBaseUrl.TrimEnd('/') + "/");
                    client.Timeout = TimeSpan.FromSeconds(Math.Max(1, timeoutSeconds));
                });
            }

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

            // API 路由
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
