using System.IO.Compression;
using System.Numerics;
using System.Text;
using TruckLib;
using TruckLib.HashFs;

namespace Autonomy;

/// <summary>
///  The game's archives (and mods), opened a second time for the scan alone. ETS2LA's own reader moves one shared file
///  position without a lock, so two threads reading through it get each other's bytes; this one has its own files and a
///  lock. It is also much faster: TruckLib searches an archive's whole table for every file it reads.
/// </summary>
public sealed class SceneFiles : IFileSystem, IDisposable
{
    private readonly record struct Entry(int Archive, long Offset, uint Size, uint Packed, bool Compressed);

    private readonly object gate = new();
    private readonly List<HashFsReaderBase?> archives = new();
    private readonly List<ZipArchive?> zips = new();
    private readonly Dictionary<ulong, Entry> plain = new();            // archives without salt: one table for all, the last one wins
    private readonly List<(int Archive, Dictionary<ulong, Entry> Files)> salted = new();
    private static readonly string[] useful = { "/def/world", "/map", "/asset", "/model", "/model2", "/prefab", "/prefab2" };

    /// <summary>Archives that could not be opened, for the log.</summary>
    public List<string> Problems { get; } = new();
    public int Files => plain.Count + salted.Sum(s => s.Files.Count);
    public char DirectorySeparator => '/';

    /// <param name="game">The game's folder (Installation.Path).</param>
    /// <param name="mods">Active mods, lowest priority first (see Mods).</param>
    public static SceneFiles Open(string game, IEnumerable<string>? mods = null)
    {
        var files = new SceneFiles();
        // The same archives in the same order as ETS2LA: by name, without the winter road pack, mods last (and they win).
        foreach (string path in Directory.GetFiles(game, "*.scs").Where(f => Path.GetFileName(f) != "dlc_winter.scs").Concat(mods ?? Array.Empty<string>()))
        {
            try { files.Add(path); }
            catch (Exception e) { files.Problems.Add($"{Path.GetFileName(path)}: {e.Message}"); }
        }
        files.plain.TrimExcess();
        return files;
    }

    /// <summary>The active mods named in the game's log (Installation.GetLogFileContents()), in the order the game mounted them.</summary>
    public static List<string> Mods(IEnumerable<string> log)
    {
        var mods = new List<string>();
        const string start = "[fs] device ", end = " mounted to mod pool";
        foreach (string line in log)
        {
            int a = line.IndexOf(start, StringComparison.Ordinal), b = line.IndexOf(end, StringComparison.Ordinal);
            if (a < 0 || b < a) continue;
            string path = line[(a + start.Length)..b];
            if (path.EndsWith(".scs", StringComparison.OrdinalIgnoreCase) || path.EndsWith(".zip", StringComparison.OrdinalIgnoreCase))
                if (!mods.Contains(path)) mods.Add(path);
        }
        return mods;
    }

    private void Add(string path)
    {
        IHashFsReader opened;
        try { opened = HashFsReader.Open(path); }
        catch (Exception) when (IsZip(path))
        {
            zips.Add(ZipFile.OpenRead(path));
            archives.Add(null);
            return;
        }
        var reader = (HashFsReaderBase)opened;
        if (!useful.Any(d => reader.EntryExists(d) == EntryType.Directory)) { reader.Dispose(); return; }
        int index = archives.Count;
        archives.Add(reader); zips.Add(null);
        var into = plain;
        if (reader.Salt != 0) salted.Add((index, into = new()));
        var done = new List<ulong>(reader.Entries.Count);
        foreach (var (hash, e) in reader.Entries)
        {
            if (e.IsDirectory) continue;
            done.Add(hash);
            if (e is EntryV2 { TobjMetadata: not null } || e is EntryV1 { IsEncrypted: true }) continue; // pictures: never needed here
            into[hash] = new Entry(index, (long)e.Offset, e.Size, e.CompressedSize, e.IsCompressed);
        }
        // Only the folders stay with the reader: it lists them, everything else is in the table.
        foreach (ulong hash in done) reader.Entries.Remove(hash);
        reader.Entries.TrimExcess();
    }

    private static bool IsZip(string path)
    {
        using var f = File.OpenRead(path);
        return f.ReadByte() == 'P' && f.ReadByte() == 'K';
    }

    private static string Clean(string path) => path.Length > 1 ? path.TrimEnd('/') : path;

    private bool Find(string path, out Entry entry, out ZipArchiveEntry? zip)
    {
        path = Clean(path);
        zip = null;
        entry = default;
        bool found = archives.Any(a => a is { Salt: 0 }) && plain.TryGetValue(CityHash.CityHash64(Encoding.UTF8.GetBytes(path[1..]), (ulong)Encoding.UTF8.GetByteCount(path) - 1), out entry);
        foreach (var (archive, files) in salted)
            if (files.TryGetValue(archives[archive]!.HashPath(path), out var e) && (!found || archive > entry.Archive)) { entry = e; found = true; }
        for (int i = zips.Count - 1; i >= 0 && (!found || i > entry.Archive); i--)
            if (zips[i]?.GetEntry(path[1..]) is { } z) { zip = z; return true; }
        return found;
    }

    public bool FileExists(string path) { lock (gate) return Find(path, out _, out _); }

    public bool DirectoryExists(string path)
    {
        lock (gate) return archives.Any(a => a?.EntryExists(path) == EntryType.Directory) || zips.Any(z => z?.Entries.Any(e => ("/" + e.FullName).StartsWith(Clean(path) + "/")) == true);
    }

    /// <summary>The files in a folder, with their full paths, from every archive that has it.</summary>
    public IList<string> GetFiles(string path)
    {
        lock (gate)
        {
            path = Clean(path);
            var all = new List<string>();
            var seen = new HashSet<string>();
            for (int i = 0; i < archives.Count; i++)
            {
                IEnumerable<string> here = archives[i] is { } a
                    ? a.EntryExists(path) == EntryType.Directory ? a.GetDirectoryListing(path, true, true).Files : Array.Empty<string>()
                    : zips[i]!.Entries.Where(e => e.Name != "" && "/" + e.FullName == path + "/" + e.Name).Select(e => "/" + e.FullName);
                foreach (string f in here) if (seen.Add(f)) all.Add(f);
            }
            return all;
        }
    }

    public byte[] ReadAllBytes(string path)
    {
        lock (gate)
        {
            if (!Find(path, out var e, out var zip)) throw new FileNotFoundException(path);
            if (zip != null)
            {
                using var s = zip.Open();
                using var copy = new MemoryStream();
                s.CopyTo(copy);
                return copy.ToArray();
            }
            var from = archives[e.Archive]!.BaseReader;
            from.BaseStream.Position = e.Offset;
            byte[] raw = from.ReadBytes((int)(e.Compressed ? e.Packed : e.Size));
            if (!e.Compressed) return raw;
            var data = new byte[e.Size];
            using var unpack = new ZLibStream(new MemoryStream(raw), CompressionMode.Decompress);
            unpack.ReadExactly(data);
            return data;
        }
    }

    public string ReadAllText(string path) => ReadAllText(path, Encoding.UTF8);
    public string ReadAllText(string path, Encoding encoding) => encoding.GetString(ReadAllBytes(path));
    public Stream Open(string path) => new MemoryStream(ReadAllBytes(path));
    public string GetParent(string path) => path[..Math.Max(path.LastIndexOf('/'), 0)];

    public void Dispose()
    {
        lock (gate)
        {
            foreach (var a in archives) a?.Dispose();
            foreach (var z in zips) z?.Dispose();
        }
    }
}

/// <summary>
///  Keeps the map of solid things around the driving truck up to date, on a background thread of its own. Update and all
///  properties may be used from any thread at any time and never wait.
/// </summary>
public sealed class SceneScan : IDisposable
{
    /// <summary>How far around the truck the field reaches, and how far the truck goes before the next one is made (metres).</summary>
    public const float Radius = 260f, Step = 100f;

    private sealed record Result(ObstacleField Field, ObstacleField Loose, Vector2 Centre, bool Ready);
    private sealed record Spot(Vector2 At);

    private readonly Func<IFileSystem?> open;
    private readonly string map;
    private readonly Action<SceneLoader, Vector2>? also;
    private readonly AutoResetEvent wake = new(false);
    private volatile Result result = new(ObstacleField.Empty, ObstacleField.Empty, default, false);
    private volatile Spot? truck;
    private volatile string state = "waiting for the truck";
    private volatile bool stop;
    private Thread? thread;

    /// <summary>Everything solid around the truck. Empty until the first look is done: see Covers.</summary>
    public ObstacleField Field => result.Field;

    /// <summary>Things the game lets you push over (cones, posts, light signs). They do not stop a truck: only to warn of or to draw.</summary>
    public ObstacleField Loose => result.Loose;

    /// <summary>"reading the map", "ready", or "no map data: reason".</summary>
    public string State => state;

    /// <summary>How long the last look around took, in milliseconds.</summary>
    public float LastTook { get; private set; }

    /// <summary>
    ///  Has this place been looked at? Where this is false, a field without obstacles means nothing at all.
    /// </summary>
    public bool Covers(Vector2 at) => result is { Ready: true } r && Vector2.DistanceSquared(at, r.Centre) <= Radius * Radius;

    /// <param name="open">Opens the game's files (SceneFiles.Open); called on the scan's thread, again later if it gives null or fails.</param>
    /// <param name="also">Called on the scan's thread after each new look, for others who want to read the map: a SceneLoader must
    ///  never be used from two threads.</param>
    public SceneScan(Func<IFileSystem?> open, string map = "europe", Action<SceneLoader, Vector2>? also = null) => (this.open, this.map, this.also) = (open, map, also);

    /// <summary>Tells the scan where the truck is (X, Z). Cheap: call it every frame.</summary>
    public void Update(Vector2 truckXZ)
    {
        if (stop || !float.IsFinite(truckXZ.X) || !float.IsFinite(truckXZ.Y)) return;
        var before = truck;
        if (before != null && Vector2.DistanceSquared(before.At, truckXZ) < 1f) return;
        truck = new Spot(truckXZ);
        if (thread == null)
        {
            thread = new Thread(Run) { IsBackground = true, Name = "Map scan", Priority = ThreadPriority.BelowNormal };
            thread.Start();
        }
        wake.Set();
    }

    private bool Moved(Vector2 from) => truck is { } t && Vector2.DistanceSquared(t.At, from) > Step * Step;

    private void Run()
    {
        SceneLoader? loader = null;
        IFileSystem? files = null;
        while (!stop)
        {
            wake.WaitOne(5000);
            if (stop || truck is not { } now) continue;
            if (result.Ready && !Moved(result.Centre)) continue;
            try
            {
                if (!result.Ready) state = "reading the map";
                if (loader == null)
                {
                    files ??= open();
                    if (files == null) { Fail("the game's files are not open"); continue; }
                    loader = new SceneLoader(files, map);
                }
                var clock = System.Diagnostics.Stopwatch.StartNew();
                Vector2 before = result.Centre, at = now.At;
                bool drove = result.Ready && Vector2.Distance(before, at) < 1000f;
                loader.Forget(at, 4500f);
                if (loader.Around(at, 1f).FirstOrDefault() == null) { Fail("nothing is known about this part of the map"); continue; }
                var solid = new List<Column[]>();
                var loose = new List<Column[]>();
                foreach (var s in loader.Solids(at, Radius)) (s.Loose ? loose : solid).Add(s.Columns);
                result = new Result(ObstacleField.Join(solid), ObstacleField.Join(loose), at, true);
                LastTook = (float)clock.Elapsed.TotalMilliseconds;
                state = "ready";
                try { also?.Invoke(loader, at); }
                catch (Exception e) { loader.Problems.Add($"reader: {e.Message}"); }

                // Work ahead: what the next two looks will need, so that they only have to be put together.
                if (drove)
                    foreach (var _ in loader.Solids(at + Vector2.Normalize(at - before) * 2f * Step, Radius))
                        if (stop || Moved(at)) break;
            }
            catch (Exception e) { Fail(e.Message); }
        }
        (files as IDisposable)?.Dispose();
    }

    // The old field stays (Covers says how far it goes); a look that failed is tried again, but not in a mad rush.
    private void Fail(string why)
    {
        state = "no map data: " + why;
        for (int i = 0; i < 50 && !stop; i++) Thread.Sleep(100);
    }

    public void Dispose()
    {
        stop = true;
        wake.Set();
    }
}
