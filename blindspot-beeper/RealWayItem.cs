using System.Numerics;
using System.Runtime.CompilerServices;

using Autonomy;
using ETS2LA.Game.Data;
using PathLib;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

namespace BlindSpotBeeper;

/// <summary>
///  A piece of the plan that follows a lane of the game's own traffic instead of the roads drawn for the map. To Pathfinding and
///  lane assist it is a junction with one way through it, so they steer along it by themselves.
/// </summary>
public sealed class RealWayItem : PlannedItem
{
    private static ulong count = 0xF5D0_0000_0000_0000;
    public required Vector3[] Line { get; init; }
    /// <summary>What the plan had after it, to go on with when Pathfinding has thrown it all away.</summary>
    public List<PlannedItem> Rest = new();

    /// <param name="from">Where the piece before it ends.</param>
    /// <param name="to">Where the piece after it starts.</param>
    [MethodImpl(MethodImplOptions.NoInlining)]
    public static RealWayItem Make(Node from, Node to, PlannedItem? before, Vector3[] line)
    {
        // Curves of about 4 m, in world coordinates.
        var curves = new List<NavCurve>();
        for (int a = 0; a + 1 < line.Length;)
        {
            int b = Math.Min(a + 4, line.Length - 1);
            if (line.Length - 1 - b < 2) b = line.Length - 1;
            float length = 0f;
            for (int i = a; i < b; i++) length += Vector3.Distance(line[i], line[i + 1]);
            curves.Add(new NavCurve
            {
                StartPosition = line[a], EndPosition = line[b], StartRotation = Facing(line, a), EndRotation = Facing(line, b), Length = length,
                SemaphoreId = -1, AllowedVehicles = AllowedVehicles.AllVehicles,
            });
            a = b;
        }
        // Its constructor reads a file for the junction, and there is none.
        var place = (ParsedPrefab)RuntimeHelpers.GetUninitializedObject(typeof(ParsedPrefab));
        var prefab = new Prefab { Uid = ++count };
        prefab.Nodes.Add(from);
        prefab.Nodes.Add(to);
        place.Prefab = prefab;
        place.Descriptor = new PrefabDescriptor();
        place.Descriptor.NavCurves.AddRange(curves);
        var path = new PrefabPath(place, from, to, curves, (Direction)0, Matrix4x4.Identity, Vector3.Zero);
        return new RealWayItem
        {
            Line = line, item = place, prefabPath = path, otherPrefabPaths = new[] { path }, startNode = from, endNode = to, lastItem = before!,
            laneIndex = 0, targetLaneIndex = 0, direction = (Direction)0,
        };
    }

    private static Quaternion Facing(Vector3[] line, int i)
    {
        Vector3 d = line[Math.Min(i + 1, line.Length - 1)] - line[Math.Max(i - 1, 0)];
        float flat = MathF.Sqrt(d.X * d.X + d.Z * d.Z);
        // -Z is ahead.
        return Quaternion.CreateFromYawPitchRoll(MathF.Atan2(-d.X, -d.Z), MathF.Atan2(d.Y, MathF.Max(flat, 1e-3f)), 0f);
    }
}
