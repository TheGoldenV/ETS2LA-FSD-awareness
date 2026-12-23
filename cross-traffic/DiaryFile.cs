namespace CrossTraffic;

/// <summary>The text file the diary goes to: never more than this one and the one before it, however long you drive.</summary>
public static class DiaryFile
{
    public const long Most = 2_000_000;     // bytes, several long evenings

    public static void Add(string folder, string line, long most = Most)
    {
        string file = Path.Combine(folder, "diary.log");
        var now = new FileInfo(file);
        if (!now.Exists) Directory.CreateDirectory(folder);
        else if (now.Length > most) File.Move(file, Path.Combine(folder, "diary-before.log"), true);
        File.AppendAllText(file, line + Environment.NewLine);
    }
}
