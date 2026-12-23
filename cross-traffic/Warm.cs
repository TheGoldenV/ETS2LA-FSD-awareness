using System.Reflection;
using System.Runtime.CompilerServices;

namespace CrossTraffic;

/// <summary>
///  .NET compiles a method the first time it is called. For what only runs in an emergency that is the worst moment: half a
///  second at 120 km/h is 17 m. So those parts are compiled beforehand, on a thread of their own with low priority.
/// </summary>
public static class Warm
{
    private static int done;

    /// <returns>The thread, null when it has been done.</returns>
    public static Thread? Up(params Type[] types)
    {
        if (Interlocked.Exchange(ref done, 1) != 0) return null;
        var thread = new Thread(() => { foreach (var t in types) Compile(t); }) { IsBackground = true, Priority = ThreadPriority.BelowNormal, Name = "FSD Awareness: getting ready" };
        thread.Start();
        return thread;
    }

    /// <returns>How many methods were compiled.</returns>
    public static int Compile(Type type)
    {
        int n = 0;
        const BindingFlags all = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance | BindingFlags.Static | BindingFlags.DeclaredOnly;
        if (type.ContainsGenericParameters) return 0;
        foreach (var m in type.GetMethods(all).Cast<MethodBase>().Concat(type.GetConstructors(all)))
        {
            if (m.IsAbstract || m.ContainsGenericParameters || m.IsStatic && m.IsConstructor) continue;
            try { RuntimeHelpers.PrepareMethod(m.MethodHandle); n++; }
            catch { }       // then it is compiled when it is needed, as before
        }
        foreach (var inner in type.GetNestedTypes(all)) n += Compile(inner);
        return n;
    }
}
