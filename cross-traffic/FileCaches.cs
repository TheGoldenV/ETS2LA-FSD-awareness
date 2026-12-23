using System.Collections;
using System.Diagnostics;
using System.Reflection;
using System.Text;
using ETS2LA.Game.PpdFiles;
using ETS2LA.Game.SiiFiles;
using TruckLib;

namespace CrossTraffic;

/// <summary>
///  Keeps ETS2LA's own readers of the game's files in one piece. They were written for one thread, but Pathfinding, the web
///  page and we all use them at once: they keep what they read in plain dictionaries (on 23 Dec one broke while two threads
///  wrote to it, and Pathfinding failed on every tick until ETS2LA was started again), and two threads that read from an
///  archive get each other's bytes, after which a booth or junction has no lanes for good.
///
///  Four things, none of which changes what they answer: a lock around the reading, dictionaries with room to spare (they
///  break while growing), a new copy of one that broke all the same, and the two lists of where things are put in whole.
///
///  Those lists (every junction, every kind of road) ETS2LA fills when the first one is asked for. Whoever asks while that is
///  going on is told "not found", and then nothing works: on 23 Dec there was no route, no steering and no picture for the
///  first part of the drive. So they are made here, on a thread of their own, as soon as the game's files are open.
/// </summary>
public static class FileCaches
{
    /// <summary>Hold this while making a ParsedRoad or ParsedPrefab: our own threads one at a time.</summary>
    public static readonly object Gate = new();

    private const BindingFlags Any = BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.Instance;
    private const int Room = 16384;

    private static readonly Dictionary<string, Kept> kept = new();
    private static readonly HashSet<string> missed = new();
    private static readonly Stopwatch clock = Stopwatch.StartNew();
    private static double nextAt;
    private static bool watching;
    private static volatile Type? broke;
    [ThreadStatic] private static bool inside;

    // One reader: its file system and its dictionaries, with how many entries each had when last looked at.
    private sealed class Kept
    {
        public required object Reader;
        public required FieldInfo Files;
        public required FieldInfo[] Tables;
        public readonly Dictionary<string, int> Seen = new();
        public readonly HashSet<string> Roomy = new();
    }

    /// <summary>Call now and then. Never throws: without it ETS2LA runs as it always did.</summary>
    /// <returns>What it did, for the log; null for nothing.</returns>
    public static string? Step()
    {
        double now = clock.Elapsed.TotalSeconds;
        if (broke is { } sick) { broke = null; return Heal(sick); }
        if (now < nextAt) return null;
        nextAt = now + 1;
        try
        {
            Watch();
            string? done = null;
            Whole();
            if (Interlocked.Exchange(ref filled, null) is { } told) done = told;
            foreach (object reader in new object?[] { SiiFileHandler.Current, PpdFileHandler.Current, PmdFileHandler() }.OfType<object>()) done = Look(reader) ?? done;
            return done;
        }
        catch (Exception e) { nextAt = now + 60; return $"File caches: left alone: {e.Message}"; }
    }

    // ---- the lists of where things are ----

    private static volatile IFileSystem? filledFor;
    private static volatile bool filling;
    private static string? filled;

    /// <summary>The lists are being made: work that can wait should, as nothing drives until they are there.</summary>
    public static bool Filling => filling;

    // Once for each game that is opened.
    private static void Whole()
    {
        // From the game itself: Pathfinding hands the files to the readers and asks its first question right after.
        if (filling || (Opened() ?? Raw(PpdFileHandler.Current)) is not { } fs || ReferenceEquals(fs, filledFor)) return;
        filling = true;
        ready.Reset();
        Hold(PpdFileHandler.Current);
        new Thread(() =>
        {
            maker = true;
            var watch = Stopwatch.StartNew();
            try
            {
                var (junctions, roads) = Fill(fs, SiiFileHandler.Current, PpdFileHandler.Current);
                filled = $"File caches: {junctions} junctions and {roads} kinds of road listed in {watch.ElapsedMilliseconds} ms";
            }
            catch (Exception e) { filled = $"File caches: lists left to ETS2LA: {(e.InnerException ?? e).Message}"; }
            finally { LetGo(PpdFileHandler.Current); filledFor = fs; filling = false; ready.Set(); }        // not again and again when it fails
        }) { IsBackground = true, Name = "FSD Awareness: lists" }.Start();
    }

    private static IFileSystem? Opened()
    {
        try { return ETS2LA.State.ApplicationState.Current.RunningGame is { IsParsed: true } game ? game.GetFileSystem() : null; }
        catch { return null; }
    }

    // An empty list is what makes whoever asks fill it: four at once take 14 s, and can leave it broken for good. So the junctions
    // get one entry for the moment it takes (they are told "not found" and ask again on the next tick), and whoever starts on
    // either list all the same waits for ours in OneAtATime.GetFiles, and then finds it in place.
    private static readonly ManualResetEventSlim ready = new(true);
    [ThreadStatic] private static bool maker;
    private const string Nobody = "tgv.nobody";

    private static void Hold(object ppd)
    {
        if (Table(ppd.GetType(), "_prefabPathCache").GetValue(ppd) is Dictionary<string, string> { Count: 0 } list) list[Nobody] = "";
    }

    private static void LetGo(object ppd)
    {
        var field = Table(ppd.GetType(), "_prefabPathCache");
        if (field.GetValue(ppd) is Dictionary<string, string> list && list.ContainsKey(Nobody)) field.SetValue(ppd, new Dictionary<string, string>());
    }

    private static IFileSystem? Raw(object reader)
    {
        var fs = reader.GetType().GetFields(Any).FirstOrDefault(f => typeof(IFileSystem).IsAssignableFrom(f.FieldType))?.GetValue(reader) as IFileSystem;
        return fs is OneAtATime one ? one.Files : fs;
    }

    /// <summary>
    ///  Makes both lists apart from everything that is running and puts them in as a whole. The same files, names and order as
    ///  ETS2LA's own; an entry it cannot use is left out, where ETS2LA would stop and leave the rest out as well.
    /// </summary>
    public static (int Junctions, int Roads) Fill(IFileSystem fs, SiiFileHandler sii, PpdFileHandler ppd)
    {
        var apart = (SiiFileHandler)Activator.CreateInstance(typeof(SiiFileHandler), true)!;
        fs = new OneAtATime(fs);
        apart.SetFileSystem(fs);
        var junctions = new Dictionary<string, string>(Room);
        foreach (string file in fs.GetFiles("/def/world/").Where(f => f.EndsWith(".sii") && f.StartsWith("/def/world/prefab.")))
        {
            // ETS2LA's own reader takes 13 s for these; only one line of each junction is needed. One written in another way goes to that reader.
            string text = fs.ReadAllText(file);
            var quick = Listed(text);
            if (quick.Count > 0 && !text.Contains("@include")) { foreach (var (name, path) in quick) junctions.TryAdd(name, path); continue; }
            foreach (var unit in apart.GetSiiFile(file)?.Units ?? new())
                if (unit.Attributes.TryGetValue("prefab_desc", out object? at) && at is string path) junctions.TryAdd(unit.Name.Split('.')[^1], path.Trim('"'));
        }
        if (junctions.Count > 0) Put(ppd, "_prefabPathCache", junctions);

        typeof(SiiFileHandler).GetMethod("PopulateRoadUnitCache", Any)!.Invoke(apart, null);
        var made = Table(typeof(SiiFileHandler), "_roadUnitCache").GetValue(apart) as IDictionary;
        if (made?.Count > 0) Put(sii, "_roadUnitCache", made);
        return (junctions.Count, made?.Count ?? 0);
    }

    /// <summary>The junctions in the text of a definition file: each one's name and the file with its lanes.</summary>
    public static List<(string Name, string Path)> Listed(string text)
    {
        var found = new List<(string, string)>();
        string? name = null;
        foreach (string raw in text.Split('\n'))
        {
            string line = raw;
            int note = line.IndexOf('#'), slashes = line.IndexOf("//", StringComparison.Ordinal);
            if (note >= 0) line = line[..note]; else if (slashes >= 0) line = line[..slashes];
            int colon = line.IndexOf(':');
            if (colon >= 0)
            {
                string key = line[..colon].Trim(), value = line[(colon + 1)..].Trim();
                if (key == "prefab_model") name = value.TrimEnd('{').Trim().Split('.')[^1];
                else if (key == "prefab_desc" && name != null) found.Add((name, value.Trim('"')));
            }
            else if (line.Contains('}')) name = null;
        }
        return found;
    }

    private static FieldInfo Table(Type type, string name) => type.GetField(name, Any) ?? throw new MissingFieldException(type.Name, name);

    private static void Put(object reader, string name, IDictionary whole)
    {
        var field = Table(reader.GetType(), name);
        if (field.GetValue(reader) is not IDictionary now || now.Count <= whole.Count) field.SetValue(reader, whole);
    }

    // In a namespace of its own that not every version has.
    private static object? PmdFileHandler() =>
        typeof(PpdFileHandler).Assembly.GetTypes().FirstOrDefault(t => t.Name == "PmdFileHandler")?.GetProperty("Current", BindingFlags.Public | BindingFlags.Static)?.GetValue(null);

    /// <summary>One look at one reader: puts the lock and the roomy dictionaries in as soon as that is safe.</summary>
    public static string? Look(object reader)
    {
        Type type = reader.GetType();
        if (!kept.TryGetValue(type.Name, out var k) || !ReferenceEquals(k.Reader, reader))
        {
            var fields = type.GetFields(Any);
            if (fields.FirstOrDefault(f => typeof(IFileSystem).IsAssignableFrom(f.FieldType)) is not { } files) return null;
            kept[type.Name] = k = new Kept { Reader = reader, Files = files, Tables = fields.Where(f => typeof(IDictionary).IsAssignableFrom(f.FieldType) && f.FieldType.IsGenericType).ToArray() };
        }
        if (k.Files.GetValue(reader) is not IFileSystem fs) return null;     // no game yet
        if (fs is not OneAtATime) k.Files.SetValue(reader, new OneAtATime(fs));

        foreach (var f in k.Tables)
        {
            if (f.GetValue(reader) is not IDictionary table) continue;
            int count = table.Count;
            bool still = k.Seen.TryGetValue(f.Name, out int was) && was == count;
            k.Seen[f.Name] = count;
            // A list of where things are is filled in one go by whoever asks first: not while that is going on.
            bool failed = Lost(table, f.Name);
            if (still && (failed || !k.Roomy.Contains(f.Name)) && Copy(f, reader)) { k.Roomy.Add(f.Name); if (failed) return $"File caches: {type.Name} had failed reads in it: it will read them again"; }
        }
        return null;
    }

    // An entry without a value is a read that failed: ETS2LA would never try again. Each gets three more chances.
    private static bool Lost(IDictionary table, string name)
    {
        try
        {
            bool any = false;
            foreach (DictionaryEntry e in table)
                if (e.Value == null)
                    for (int i = 0; i < 3 && !any; i++) any = missed.Add($"{name}/{e.Key}/{i}");
            return any;
        }
        catch (InvalidOperationException) { return false; }     // being written to: next time
    }

    // A new dictionary with the same entries and a lot of room. What somebody adds to the old one meanwhile is read again.
    private static bool Copy(FieldInfo field, object reader)
    {
        for (int i = 0; i < 5; i++)
            try
            {
                var old = (IDictionary)field.GetValue(reader)!;
                var made = (IDictionary)Activator.CreateInstance(field.FieldType, Math.Max(Room, old.Count * 2))!;
                foreach (DictionaryEntry e in old) if (e.Value != null) made[e.Key] = e.Value;
                field.SetValue(reader, made);
                return true;
            }
            catch (Exception e) when (e is InvalidOperationException or NullReferenceException) { Thread.Sleep(5); }
        return false;
    }

    private static string? Heal(Type type)
    {
        if (!kept.TryGetValue(type.Name, out var k)) { object? now = type.GetProperty("Current", BindingFlags.Public | BindingFlags.Static)?.GetValue(null); if (now == null) return null; Look(now); if (!kept.TryGetValue(type.Name, out k)) return null; }
        return Heal(k.Reader);
    }

    /// <summary>Two threads wrote at once and broke it: from then on every use throws. A copy works again.</summary>
    public static string? Heal(object reader)
    {
        int copied = reader.GetType().GetFields(Any).Where(f => typeof(IDictionary).IsAssignableFrom(f.FieldType) && f.FieldType.IsGenericType).Count(f => Copy(f, reader));
        return copied == 0 ? null : $"File caches: ETS2LA's {reader.GetType().Name} broke while two threads used it: repaired, no restart needed";
    }

    // ETS2LA catches these itself and logs them each tick, so the only way to hear of one is as it is thrown.
    private static void Watch()
    {
        if (watching) return;
        watching = true;
        AppDomain.CurrentDomain.FirstChanceException += (_, e) =>
        {
            if (inside || broke != null || !Broken(e.Exception)) return;
            inside = true;
            try
            {
                foreach (var frame in new StackTrace(false).GetFrames())
                    if (frame.GetMethod()?.DeclaringType is { Name: "SiiFileHandler" or "PpdFileHandler" or "PmdFileHandler" } type) { broke = type; break; }
            }
            catch { }
            finally { inside = false; }
        };
    }

    /// <summary>What a dictionary says that two threads wrote to at once.</summary>
    public static bool Broken(Exception e) => e is InvalidOperationException && e.Message.Contains("non-concurrent");

    /// <summary>ETS2LA's own file system, asked by one thread at a time.</summary>
    public sealed class OneAtATime(IFileSystem files) : IFileSystem
    {
        // One lock for each set of archives, however many readers they were handed to.
        private readonly object gate = gates.GetValue(files, _ => new object());
        private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<IFileSystem, object> gates = new();
        public IFileSystem Files => files;
        public char DirectorySeparator => files.DirectorySeparator;
        public bool FileExists(string path) { lock (gate) return files.FileExists(path); }
        public bool DirectoryExists(string path) { lock (gate) return files.DirectoryExists(path); }
        public IList<string> GetFiles(string path)
        {
            if (filling && !maker && path.TrimEnd('/') == "/def/world" && ready.Wait(20000)) return new List<string>();
            lock (gate) return files.GetFiles(path);
        }
        public byte[] ReadAllBytes(string path) { lock (gate) return files.ReadAllBytes(path); }
        public string ReadAllText(string path) { lock (gate) return files.ReadAllText(path); }
        public string ReadAllText(string path, Encoding encoding) { lock (gate) return files.ReadAllText(path, encoding); }
        public string GetParent(string path) => files.GetParent(path);

        // Read out here: a stream handed on would be read outside the lock.
        public Stream Open(string path)
        {
            lock (gate)
            {
                using var from = files.Open(path);
                var all = new MemoryStream();
                from.CopyTo(all);
                all.Position = 0;
                return all;
            }
        }
    }
}
