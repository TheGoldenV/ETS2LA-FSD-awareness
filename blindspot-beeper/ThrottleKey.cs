using System.Diagnostics;
using System.Runtime.InteropServices;

namespace BlindSpotBeeper;

/// <summary>
///  Your throttle key (W or arrow up), read from the keyboard while the game is in front. The game only reports the total
///  throttle, capped at 1: with ETS2LA already asking for full throttle, your key adds nothing to it and could not be seen.
/// </summary>
internal static class ThrottleKey
{
    private const long Held = 250; // ms: a tap is not taking over
    private static readonly object gate = new();
    private static long readAt = -1000, since = -1;
    private static uint lastPid;
    private static bool lastIsGame, down;

    [DllImport("user32.dll")] private static extern short GetAsyncKeyState(int key);
    [DllImport("user32.dll")] private static extern IntPtr GetForegroundWindow();
    [DllImport("user32.dll")] private static extern uint GetWindowThreadProcessId(IntPtr window, out uint pid);

    public static bool Down()
    {
        lock (gate)
        {
            long now = Environment.TickCount64;
            if (now - readAt < 15) return down;
            // Not looked at for a while: a hold seen before that does not count on.
            if (now - readAt > 500) since = -1;
            readAt = now;
            bool pressed = ((GetAsyncKeyState(0x57) | GetAsyncKeyState(0x26)) & 0x8000) != 0 && GameInFront();
            if (!pressed) since = -1;
            else if (since < 0) since = now;
            return down = pressed && now - since >= Held;
        }
    }

    internal static bool GameInFront()
    {
        GetWindowThreadProcessId(GetForegroundWindow(), out uint pid);
        if (pid == lastPid) return lastIsGame;
        lastPid = pid;
        try { using var p = Process.GetProcessById((int)pid); lastIsGame = p.ProcessName is "eurotrucks2" or "amtrucks"; }
        catch { lastIsGame = false; }
        return lastIsGame;
    }
}

/// <summary>Your brake key (S or arrow down), the same way: the game's brake is partly our own.</summary>
internal static class BrakeKey
{
    [DllImport("user32.dll")] private static extern short GetAsyncKeyState(int key);
    public static bool Down() => ((GetAsyncKeyState(0x53) | GetAsyncKeyState(0x28)) & 0x8000) != 0 && ThrottleKey.GameInFront();
}
