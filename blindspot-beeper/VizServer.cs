using System.Collections.Concurrent;
using System.Net;
using System.Net.WebSockets;
using System.Text;

namespace BlindSpotBeeper;

/// <summary>A websocket on this computer only, that sends each frame to whoever is listening.</summary>
public sealed class VizServer : IDisposable
{
    private sealed class Client { public required WebSocket Socket; public Task Sending = Task.CompletedTask; }

    private readonly HttpListener listener = new();
    private readonly ConcurrentDictionary<Guid, Client> clients = new();

    public int Clients => clients.Count;

    /// <summary>Throws if the port is taken.</summary>
    public VizServer(int port)
    {
        listener.Prefixes.Add($"http://localhost:{port}/");
        listener.Start();
        _ = Task.Run(Listen);
    }

    public void Send(string message)
    {
        var bytes = Encoding.UTF8.GetBytes(message);
        foreach (var (id, client) in clients)
        {
            if (client.Socket.State != WebSocketState.Open) { clients.TryRemove(id, out _); continue; }
            // A slow listener misses frames rather than queueing them.
            if (!client.Sending.IsCompleted) continue;
            client.Sending = client.Socket.SendAsync(bytes, WebSocketMessageType.Text, true, CancellationToken.None);
        }
    }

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
                _ = Task.Run(() => Hold(socket));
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
