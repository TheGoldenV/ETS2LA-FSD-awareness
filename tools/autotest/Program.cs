using System.Reflection;
using System.Runtime.Loader;

// Runs every "...Tests.Run(Action<string, bool>)" in this folder, side by side. With an argument: only those whose name has it.
string home = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "ETS2LA", "current");
AssemblyLoadContext.Default.Resolving += (context, name) =>
    new[] { home, Path.Combine(home, "Libraries", "tumppi066.pathlib") }.Select(d => Path.Combine(d, name.Name + ".dll")).Where(File.Exists)
        .Select(context.LoadFromAssemblyPath).FirstOrDefault();

string want = args.FirstOrDefault() ?? "";
var suites = Assembly.GetExecutingAssembly().GetTypes().Where(t => t.Name.EndsWith("Tests") && t.Name.Contains(want, StringComparison.OrdinalIgnoreCase))
    .Select(t => (t.Name, Run: t.GetMethod("Run", [typeof(Action<string, bool>)]))).Where(x => x.Run != null).ToList();
int failed = 0;
Parallel.ForEach(suites, new ParallelOptions { MaxDegreeOfParallelism = 4 }, suite =>
{
    var clock = System.Diagnostics.Stopwatch.StartNew();
    var lines = new List<string>();
    int bad = 0;
    void Check(string what, bool ok) { lock (lines) { if (!ok) bad++; lines.Add($"{(ok ? "ok  " : "FAIL")} {suite.Name}: {what}"); } }
    try { suite.Run!.Invoke(null, [(Action<string, bool>)Check]); }
    catch (Exception e) { Check($"stopped: {e.InnerException ?? e}", false); }
    Interlocked.Add(ref failed, bad);
    lock (suites) { foreach (var l in lines) Console.WriteLine(l); Console.WriteLine($"     {suite.Name} {lines.Count} checks, {bad} failed, {clock.Elapsed.TotalSeconds:F1} s"); }
});
return failed == 0 ? 0 : 1;
