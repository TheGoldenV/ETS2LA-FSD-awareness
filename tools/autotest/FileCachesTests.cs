using System.Collections;
using System.Net.Sockets;
using System.Net.WebSockets;
using System.Reflection;
using System.Text;
using BlindSpotBeeper;
using CrossTraffic;
using ETS2LA.Game.SiiFiles;
using TruckLib;

public static class FileCachesTests
{
    const BindingFlags Any = BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.Instance;

    // Counts how many threads are in it at once.
    sealed class Busy : IFileSystem
    {
        int now; public int Most;
        T In<T>(T what) { int n = Interlocked.Increment(ref now); if (n > Most) Most = n; Thread.Sleep(1); Interlocked.Decrement(ref now); return what; }
        public char DirectorySeparator => '/';
        public bool FileExists(string path) => In(true);
        public bool DirectoryExists(string path) => In(true);
        public IList<string> GetFiles(string path) => In(new List<string>());
        public byte[] ReadAllBytes(string path) => In(new byte[3]);
        public string ReadAllText(string path) => In("");
        public string ReadAllText(string path, Encoding encoding) => In("");
        public Stream Open(string path) => In(new MemoryStream(new byte[5]));
        public string GetParent(string path) => "";
    }

    sealed class World(Dictionary<string, string> files) : IFileSystem
    {
        public char DirectorySeparator => '/';
        public bool FileExists(string path) => files.ContainsKey(path);
        public bool DirectoryExists(string path) => true;
        public IList<string> GetFiles(string path) => files.Keys.ToList();
        public byte[] ReadAllBytes(string path) => Encoding.UTF8.GetBytes(files[path]);
        public string ReadAllText(string path) => files[path];
        public string ReadAllText(string path, Encoding encoding) => files[path];
        public Stream Open(string path) => new MemoryStream(ReadAllBytes(path));
        public string GetParent(string path) => "/def/world";
    }

    static IDictionary Table(object reader, string name) => (IDictionary)reader.GetType().GetField(name, Any)!.GetValue(reader)!;

    // What two threads leave behind: a chain of entries that never ends.
    static void Break(object reader, string name)
    {
        var table = Table(reader, name);
        for (int i = 0; i < 40; i++) table[$"/a{i}"] = null;
        var entries = (Array)table.GetType().GetField("_entries", Any)!.GetValue(table)!;
        for (int i = 0; i < 40; i++) { object e = entries.GetValue(i)!; e.GetType().GetField("next", Any)!.SetValue(e, i); entries.SetValue(e, i); }
        Array.Fill((int[])table.GetType().GetField("_buckets", Any)!.GetValue(table)!, 1);
    }

    public static void Run(Action<string, bool> check)
    {
        var fs = new Busy();
        var one = new FileCaches.OneAtATime(fs);
        Parallel.For(0, 200, new ParallelOptions { MaxDegreeOfParallelism = 8 }, i => { if (i % 3 == 0) one.ReadAllBytes("a"); else if (i % 3 == 1) one.Open("b").Dispose(); else one.FileExists("c"); });
        check($"one thread at a time in the archives (most at once: {fs.Most})", fs.Most == 1);

        var reader = SiiFileHandler.Current;
        FieldInfo files = reader.GetType().GetFields(Any).First(f => typeof(IFileSystem).IsAssignableFrom(f.FieldType));
        reader.SetFileSystem(fs);
        FileCaches.Step();
        check("ETS2LA's reader has the lock in front of its files", files.GetValue(reader) is FileCaches.OneAtATime);
        object before = Table(reader, "_siiFileCache");
        Thread.Sleep(1100); FileCaches.Step();
        object roomy = Table(reader, "_siiFileCache");
        check("and a dictionary that does not have to grow", !ReferenceEquals(before, roomy) && (int)roomy.GetType().GetMethod("EnsureCapacity")!.Invoke(roomy, [0])! >= 10000);
        Thread.Sleep(1100); FileCaches.Step();
        check("once, not every second", ReferenceEquals(roomy, Table(reader, "_siiFileCache")));

        Break(reader, "_siiFileCache");
        bool threw = false;
        try { reader.GetSiiFile("/nothing"); } catch (InvalidOperationException e) { threw = FileCaches.Broken(e); }
        check("the error of 23 Dec comes back", threw);
        string? said = FileCaches.Step();
        check($"and is mended: {said}", said?.Contains("repaired") == true);
        bool fine = true;
        try { for (int i = 0; i < 3000; i++) { var t = Table(reader, "_siiFileCache"); _ = t.Contains($"/nothing{i}"); } } catch { fine = false; }
        check("after which it works again", fine);
        check("another error is none of its business", !FileCaches.Broken(new InvalidOperationException("Sequence contains no elements")));

        // ---- the lists of where things are ----
        string text = "SiiNunit\r\n{\r\n# prefab_model : prefab.no {\r\nprefab_model : prefab.at_1400l\r\n{\r\n\tprefab_desc: \"/prefab2/a.ppd\"\t# lanes\r\n\tcategory: \"x\"\r\n}\r\nprefab_model: prefab.b {\r\n model_desc: \"/b.pmd\"\r\n}\r\nprefab_model : prefab.dlc.c2 {\r\nprefab_desc : \"/c.ppd\"\r\n}\r\n}\r\n";
        var listed = FileCaches.Listed(text);
        check($"junctions read from a definition file: {string.Join(", ", listed)}", listed.SequenceEqual([("at_1400l", "/prefab2/a.ppd"), ("c2", "/c.ppd")]));
        var world = new World(new() { ["/def/world/prefab.one.sii"] = text, ["/def/world/prefab_corner.sii"] = text.Replace("at_1400l", "corner"), ["/def/world/road_look.sii"] = "SiiNunit\n{\nroad_look : road.ger2\n{\n name: \"x\"\n}\n}\n" });
        var ppd = (ETS2LA.Game.PpdFiles.PpdFileHandler)Activator.CreateInstance(typeof(ETS2LA.Game.PpdFiles.PpdFileHandler), true)!;
        var sii = (SiiFileHandler)Activator.CreateInstance(typeof(SiiFileHandler), true)!;
        Table(ppd, "_prefabPathCache")["tgv.nobody"] = "";
        var put = FileCaches.Fill(world, sii, ppd);
        check($"both lists put in whole: {put}", put == (2, 1) && Table(ppd, "_prefabPathCache").Count == 2 && Table(ppd, "_prefabPathCache").Contains("at_1400l") && Table(sii, "_roadUnitCache").Contains("road.ger2"));
        var none = FileCaches.Fill(new World(new()), sii, ppd);
        check("no files, no change", none.Junctions == 0 && Table(ppd, "_prefabPathCache").Count == 2);

        // ---- standing still ----
        check("a short wait is not worth a line", FsdAwareness.StoodStill.Line(0.4, 0.4, 1, 5, 90) == null);
        string? still = FsdAwareness.StoodStill.Line(10.1, 10.0, 1, 5.1, 91);
        check($"a long one says what it was: {still}", still?.Contains("10.1 s") == true && still.Contains("clearing memory (all of it)"));
        check("also when it was something else", FsdAwareness.StoodStill.Line(3, 0.1, 0, 5.1, 91)?.Contains("the PC had no time") == true);
        check("nor is a PC that was asleep", FsdAwareness.StoodStill.Line(4000, 0, 0, 5, 50) == null);
        string? heard = null;
        var meter = new FsdAwareness.StoodStill(l => heard = l);
        meter.Start(); Thread.Sleep(500); meter.Stop();
        check($"nothing said while all is well ({heard ?? "silent"})", heard == null);

        // ---- the send nobody looked at ----
        int unwatched = 0;
        TaskScheduler.UnobservedTaskException += (_, e) => { if (e.Exception.ToString().Contains("WebSocket") || e.Exception.ToString().Contains("control")) Interlocked.Increment(ref unwatched); };
        [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
        static void Lose() { var t = Task.Run(() => throw new Exception("control")); while (!t.IsCompleted) Thread.Sleep(1); }
        static void Collect() { for (int i = 0; i < 5; i++) { GC.Collect(); GC.WaitForPendingFinalizers(); Thread.Sleep(20); } }
        Lose(); Collect();
        check("a task nobody looks at does reach ETS2LA's handler", unwatched == 1);
        unwatched = 0;

        var probe = new TcpListener(System.Net.IPAddress.Loopback, 0); probe.Start(); int port = ((System.Net.IPEndPoint)probe.LocalEndpoint).Port; probe.Stop();
        using (var server = new VizServer(port))
        {
            string big = new('x', 4_000_000);
            for (int i = 0; i < 6; i++)
            {
                var page = new ClientWebSocket();
                page.ConnectAsync(new Uri($"ws://localhost:{port}/"), CancellationToken.None).Wait(5000);
                for (int w = 0; w < 100 && server.Clients == 0; w++) Thread.Sleep(5);
                server.Send(big);           // the page does not read it: the send hangs
                Thread.Sleep(20);
                page.Abort();               // and now the page is gone
                for (int s = 0; s < 5; s++) { server.Send(big); Thread.Sleep(10); }
            }
            for (int w = 0; w < 200 && server.Clients > 0; w++) Thread.Sleep(10);
            check("pages that went away are forgotten", server.Clients == 0);
        }
        Collect();
        check($"a page that goes away in the middle of a send no longer closes ETS2LA ({unwatched} unwatched)", unwatched == 0);
    }
}
