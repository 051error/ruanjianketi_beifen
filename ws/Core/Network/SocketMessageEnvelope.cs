using System;
using System.Collections.Generic;
using System.Text.Json;
using System.Text.Json.Serialization;

namespace WarehouseGridSimulation.Core.Network
{
    public static class SocketAction
    {
        public const string Dispatch = "dispatch";
        public const string DispatchAck = "dispatch_ack";
        public const string Query = "query";
        public const string QueryAck = "query_ack";
        public const string GetStations = "get_stations";
        public const string StationsAck = "stations_ack";
    }

    public class NetworkStationItem
    {
        public int Id { get; set; }
        public string Name { get; set; }
        public string Type { get; set; }
        public int X { get; set; }
        public int Y { get; set; }
    }

    /// <summary>
    /// TCP / UDP 通用报文信封。
    /// 遵循统一的 JSON 载荷规范，解决流式套接字与数据报传输中的统一协议封装。
    /// </summary>
    public class SocketMessageEnvelope
    {
        [JsonPropertyName("action")]
        public string Action { get; set; }

        [JsonPropertyName("taskId")]
        public string TaskId { get; set; }

        [JsonPropertyName("taskType")]
        public string TaskType { get; set; } = "Move";

        [JsonPropertyName("source")]
        public string Source { get; set; }

        [JsonPropertyName("destination")]
        public string Destination { get; set; }

        [JsonPropertyName("success")]
        public bool Success { get; set; }

        [JsonPropertyName("status")]
        public string Status { get; set; }

        [JsonPropertyName("internalStatus")]
        public string InternalStatus { get; set; }

        [JsonPropertyName("assignedRobotId")]
        public int? AssignedRobotId { get; set; }

        [JsonPropertyName("message")]
        public string Message { get; set; }

        [JsonPropertyName("errorMessage")]
        public string ErrorMessage { get; set; }

        [JsonPropertyName("failureReason")]
        public string FailureReason { get; set; }

        [JsonPropertyName("isConflict")]
        public bool IsConflict { get; set; }

        [JsonPropertyName("stations")]
        public List<NetworkStationItem> Stations { get; set; }

        private static readonly JsonSerializerOptions JsonOptions = new JsonSerializerOptions
        {
            PropertyNameCaseInsensitive = true,
            DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull
        };

        public static string Serialize(SocketMessageEnvelope envelope)
        {
            if (envelope == null) return "{}";
            return JsonSerializer.Serialize(envelope, JsonOptions);
        }

        public static SocketMessageEnvelope Deserialize(string json)
        {
            if (string.IsNullOrWhiteSpace(json)) return null;
            try
            {
                return JsonSerializer.Deserialize<SocketMessageEnvelope>(json, JsonOptions);
            }
            catch
            {
                return null;
            }
        }
    }
}
