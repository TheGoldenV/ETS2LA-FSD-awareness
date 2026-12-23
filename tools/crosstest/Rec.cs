using System.Numerics;
using CrossTraffic;

static class DiaryTests
{
    public static void Run(Action<string, bool> check)
    {
        string folder = Path.Combine(Path.GetTempPath(), "tgv-diary-" + Guid.NewGuid().ToString("N"));
        for (int i = 0; i < 2000; i++) DiaryFile.Add(folder, $"{i} a line about as long as the ones it gets", 5000);
        var files = new DirectoryInfo(folder).GetFiles();
        check($"diary: never more than two small files ({string.Join(", ", files.Select(f => $"{f.Name} {f.Length}"))})", files.Length == 2 && files.All(f => f.Length < 5200));
        check("diary: the newest line is in it", File.ReadLines(Path.Combine(folder, "diary.log")).Last().StartsWith("1999 "));
        Directory.Delete(folder, true);

        string? Drive(params (float Damage, int Trailers, float Speed, float Z)[] steps)
        {
            var impact = new Impact();
            string? found = null;
            for (int i = 0; i < steps.Length; i++)
                found ??= impact.Check(i * 0.3, steps[i].Damage, steps[i].Trailers, steps[i].Speed, new Vector3(0, 0, steps[i].Z), out _);
            return found;
        }
        check("hit: new damage", Drive((0.02f, 1, 20, 0), (0.025f, 1, 20, 6))?.Contains("damage") == true);
        check("hit: ordinary wear is not", Drive((0.02f, 1, 20, 0), (0.020001f, 1, 20, 6)) == null);
        check("hit: coupling a damaged trailer is not", Drive((0.02f, 0, 1, 0), (0.2f, 1, 1, 0)) == null);
        check("hit: sudden stop", Drive((0, 1, 20, 0), (0, 1, 8, 4))?.Contains("km/h") == true);
        check("hit: hard braking is not", Drive((0, 1, 25, 0), (0, 1, 22.6f, 7), (0, 1, 20.2f, 13)) == null);
        string? Braked(float brake, float from, float to)
        {
            var impact = new Impact();
            impact.Check(0, 0, 1, from, default, out _, brake);
            return impact.Check(0.3, 0, 1, to, default, out _, 0f);
        }
        check("hit: 16 m/s² with the brake fully on is braking (21 Dec 22:40:17)", Braked(1f, 25f, 20.2f) == null);
        check("hit: 16 m/s² with half the brake is braking (20 Dec 14:24:48)", Braked(0.5f, 25f, 20.2f) == null);
        check("hit: 26 to 0 km/h without the brake is a hit (20 Dec 14:18:05)", Braked(0f, 7.2f, 0f)?.Contains("km/h") == true);
        check("hit: 90 to 56 km/h in 0.3 s with half the brake is a hit (20 Dec 14:27:42)", Braked(0.5f, 25f, 15.5f)?.Contains("km/h") == true);
        check("hit: being put elsewhere is not", Drive((0, 1, 25, 0), (0.1f, 1, 0, 500)) == null);
    }
}
