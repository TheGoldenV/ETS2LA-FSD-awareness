using System.Collections.Concurrent;
using System.Net;
using System.Net.WebSockets;
using System.Text;

namespace BlindSpotBeeper;

/// <summary>A websocket on this computer only, that sends each frame to whoever is listening.</summary>
public sealed class VizServer : IDisposable
{
    private sealed class Client { public required WebSocket Socket; public Task Sending = Task.CompletedTask; public readonly Dictionary<(int, int), int> Has = new(); }

    private readonly HttpListener listener = new();
    private readonly ConcurrentDictionary<Guid, Client> clients = new();

    public int Clients => clients.Count;

    /// <summary>Throws if the port is taken.</summary>
    public VizServer(int port)
    {
        listener.Prefixes.Add($"http://localhost:{port}/");
        listener.Start();
        Watch(Task.Run(Listen));
    }

    /// <param name="message">A JSON object.</param>
    /// <param name="tiles">The shapes around the truck: each page gets those it does not have yet, a few with every frame.</param>
    public void Send(string message, IReadOnlyCollection<Autonomy.Shapes.Tile>? tiles = null)
    {
        var bytes = Encoding.UTF8.GetBytes(message);
        foreach (var (id, client) in clients)
        {
            if (client.Socket.State != WebSocketState.Open) { clients.TryRemove(id, out _); continue; }
            // A slow listener misses frames rather than queueing them.
            if (!client.Sending.IsCompleted) continue;
            // A page that is closed or reloaded breaks the send that is under way.
            try { Watch(client.Sending = client.Socket.SendAsync(tiles == null ? bytes : With(message, client.Has, tiles) is { } more ? Encoding.UTF8.GetBytes(more) : bytes, WebSocketMessageType.Text, true, CancellationToken.None)); }
            catch { clients.TryRemove(id, out _); }
        }
    }

    /// <summary>The message with the next squares in it, null when the page has them all.</summary>
    public static string? With(string message, Dictionary<(int, int), int> has, IReadOnlyCollection<Autonomy.Shapes.Tile> tiles, int most = 3)
    {
        // One that went out of reach is forgotten by the page as well, so it is sent again when it comes back.
        if (has.Count > 0) { var here = tiles.Select(t => t.Key).ToHashSet(); foreach (var gone in has.Keys.Where(k => !here.Contains(k)).ToList()) has.Remove(gone); }
        var next = tiles.Where(t => has.TryGetValue(t.Key, out int v) ? v != t.Version : t.Data != null).OrderBy(t => t.Version).Take(most).ToList();
        if (next.Count == 0) return null;
        foreach (var t in next) has[t.Key] = t.Version;
        return $"{message[..^1]},\"tiles\":[{string.Join(",", next.Select(t => $"{{\"x\":{t.X},\"z\":{t.Z},\"d\":{(t.Data == null ? "null" : $"\"{t.Data}\"")}}}"))}]}}";
    }

    /// <summary>
    ///  Somebody has to look at how a task ended: ETS2LA takes a failure nobody looked at for a fatal one and shuts down. That
    ///  is how it closed on 23 Dec at 07:30, over a web page that went away.
    /// </summary>
    public static void Watch(Task task) => task.ContinueWith(t => _ = t.Exception, CancellationToken.None, TaskContinuationOptions.OnlyOnFaulted | TaskContinuationOptions.ExecuteSynchronously, TaskScheduler.Default);

    private async Task Listen()
    {
        while (listener.IsListening)
        {
            try
            {
                var context = await listener.GetContextAsync();
                if (!context.Request.IsWebSocketRequest)
                {
                    context.Response.StatusCode = 400;
                    context.Response.Close();
                    continue;
                }
                var socket = (await context.AcceptWebSocketAsync(null)).WebSocket;
                Watch(Task.Run(() => Hold(socket)));
            }
            catch when (!listener.IsListening) { }
            catch { await Task.Delay(500); }
        }
    }

    // Nothing is expected from the page; reading is how a closed one is noticed.
    private async Task Hold(WebSocket socket)
    {
        var id = Guid.NewGuid();
        clients[id] = new Client { Socket = socket };
        var buffer = new byte[256];
        try
        {
            while (socket.State == WebSocketState.Open)
                if ((await socket.ReceiveAsync(buffer, CancellationToken.None)).MessageType == WebSocketMessageType.Close)
                    break;
        }
        catch { }
        finally
        {
            clients.TryRemove(id, out _);
            socket.Dispose();
        }
    }

    public void Dispose()
    {
        listener.Close();
        foreach (var client in clients.Values) client.Socket.Abort();
        clients.Clear();
    }
}
