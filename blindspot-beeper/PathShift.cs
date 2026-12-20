using System.Numerics;
using System.Reflection;

using ETS2LA.Game.Data;
using PathLib;

namespace BlindSpotBeeper;

/// <summary>
///  Moves Pathfinding's planned path across into the other lane of a two-way road, and back, so
///  ETS2LA's own steering takes you there. It works on copies of the road pieces under the path
///  item you are on: the map's own roads are never written to. Restore puts the originals back.
/// </summary>
internal sealed class PathShift
{
    private static readonly MethodInfo Copy =
        typeof(object).GetMethod("MemberwiseClone", BindingFlags.Instance | BindingFlags.NonPublic)!;

    private sealed class Piece
    {
        public required ParsedRoad Original;
        public ParsedRoad? Shifted;
        public float A0, A1;                    // metres along the item at the road's start and end
        public float Home0, Home1, Width0, Width1;
        public bool TwoWay;                     // one lane your way, the other way right beside it
    }

    private readonly List<Piece> pieces = new();
    private (float Near, float Far)[] lines = Array.Empty<(float, float)>();
    private readonly int side, lane;            // the item's lane: 0 left, 1 right; index on that side
    private readonly IParsedItem original;

    public PlannedItem Item { get; }
    public float Length { get; }
    public bool Applied { get; private set; }

    /// <summary>Back in your own lane by the end of the item (passing), or not (a lane change).</summary>
    public bool Settle { get; private set; } = true;

    private PathShift(PlannedItem item, int side, int lane)
    {
        Item = item;
        original = item.item;
        this.side = side;
        this.lane = lane;
        Length = item.GetLength();
    }

    /// <summary>Reads the road pieces of the item you are on. Null on a junction or an odd lane.</summary>
    /// <summary>
    ///  Reads the road pieces of the item you are on, for moving the path across to the other
    ///  direction's nearest lane, or with `toLane` (a lane index as Pathfinding numbers them, same
    ///  half of the road) to that lane. Null on a junction or an odd lane.
    /// </summary>
    public static PathShift? Read(PlannedItem item, int toLane = 0)
    {
        if (item.prefabPath != null || item.laneIndex == 0) return null;
        List<ParsedRoad> roads = item.item switch
        {
            ParsedRoad one => new() { one },
            ParsedRoadList list => list.Roads.ToList(),
            _ => new(),
        };
        if (roads.Count == 0) return null;

        var shift = new PathShift(item, item.laneIndex < 0 ? 0 : 1, Math.Abs(item.laneIndex) - 1);
        foreach (var road in roads)
        {
            float[] mine = shift.side == 1 ? road.RightLaneOffsetsEnd : road.LeftLaneOffsetsEnd;
            float[] other = shift.side == 1 ? road.LeftLaneOffsetsEnd : road.RightLaneOffsetsEnd;
            if (shift.lane >= mine.Length) return null;
            float[] mineStart = (shift.side == 1 ? road.RightLaneOffsetsStart : road.LeftLaneOffsetsStart) ?? mine;
            float[] otherStart = (shift.side == 1 ? road.LeftLaneOffsetsStart : road.RightLaneOffsetsStart) ?? other;

            var piece = new Piece
            {
                Original = road,
                A0 = shift.Along(road.InterpolateLane(0f, (Side)shift.side, shift.lane, 0f).Position),
                A1 = shift.Along(road.InterpolateLane(1f, (Side)shift.side, shift.lane, 0f).Position),
                Home0 = mineStart[shift.lane],
                Home1 = mine[shift.lane],
            };
            if (toLane != 0)
            {
                int index = Math.Abs(toLane) - 1;
                if ((toLane < 0 ? 0 : 1) != shift.side || index >= mine.Length) return null;
                piece.Width0 = mineStart[index] - piece.Home0;
                piece.Width1 = mine[index] - piece.Home1;
                shift.Settle = false;
            }
            else if (other.Length > 0)
            {
                // The other way's lane nearest yours: the one you would pass in.
                int near = Enumerable.Range(0, other.Length).MinBy(i => MathF.Abs(other[i] - mine[shift.lane]));
                piece.Width0 = otherStart[near] - piece.Home0;
                piece.Width1 = other[near] - piece.Home1;
            }
            // Lanes right beside each other leave no room for a barrier or a central reserve.
            piece.TwoWay = mine.Length == 1 && other.Length >= 1
                           && MathF.Abs(piece.Width0) is >= 2.5f and <= 5.2f && MathF.Abs(piece.Width1) is >= 2.5f and <= 5.2f;
            shift.pieces.Add(piece);
        }
        shift.pieces.Sort((a, b) => MathF.Min(a.A0, a.A1).CompareTo(MathF.Min(b.A0, b.A1)));
        shift.lines = shift.pieces.Select(_ => (0f, 0f)).ToArray();
        return shift;
    }

    /// <summary>Metres along the item.</summary>
    public float Along(Vector3 position)
    {
        float f = Item.GetFactorFor(position);
        return ((int)Item.direction == 1 ? 1f - f : f) * Length;
    }

    /// <summary>Why this stretch cannot be used, or null if it can.</summary>
    public string? Unsuitable(float from, float to)
    {
        if (to > Length - 30f) return "the road piece ends too soon (junction coming)";
        foreach (var p in pieces)
        {
            if (MathF.Max(p.A0, p.A1) < from || MathF.Min(p.A0, p.A1) > to) continue;
            if (!p.TwoWay) return "not a two-way road with one lane each way";
        }
        return null;
    }

    /// <summary>
    ///  Your own lane from `from` to the end of the item, as the map has it (not shifted), and
    ///  how far past `from` it starts.
    /// </summary>
    public (List<Vector3> Points, float Start) HomeLane(float from)
    {
        var points = new List<(float A, Vector3 P)>();
        foreach (var p in pieces)
        {
            if (MathF.Max(p.A0, p.A1) < from) continue;
            int n = Math.Max(2, (int)(MathF.Abs(p.A1 - p.A0) / 8f) + 1);
            for (int k = 0; k <= n; k++)
            {
                float t = k / (float)n, a = p.A0 + (p.A1 - p.A0) * t;
                if (a >= from) points.Add((a, p.Original.InterpolateLane(t, (Side)side, lane, 0f).Position));
            }
        }
        points.Sort((x, y) => x.A.CompareTo(y.A));
        return (points.Select(x => x.P).ToList(), points.Count == 0 ? 0f : points[0].A - from);
    }

    /// <summary>Typical width between your lane and the other one, metres.</summary>
    public float Width => pieces.Count == 0 ? 4.5f : MathF.Max(2.5f, MathF.Abs(pieces[^1].Width1));

    private List<(float Near, float Far)> Ranges() =>
        pieces.Select(p => (MathF.Min(p.A0, p.A1), MathF.Max(p.A0, p.A1))).ToList();

    /// <summary>How far across the path is at `at`: 0 your lane, 1 the other.</summary>
    public float At(float at) => TwoWayMath.At(Ranges(), lines, at);

    /// <summary>Moves the path toward `want` (0 or 1), never under the truck at `at`.</summary>
    public void Step(float at, float want, float look, float most, float? now = null)
    {
        var ranges = Ranges();
        var next = TwoWayMath.Lines(ranges, at, now ?? At(at), want, look, most, Settle ? Length : float.MaxValue);
        for (int i = 0; i < pieces.Count; i++)
        {
            if (float.IsNaN(next[i].Near)) continue;
            lines[i] = next[i];
            Piece p = pieces[i];
            // Which end of the line belongs to the road's start.
            bool forward = p.A0 <= p.A1;
            float p0 = forward ? lines[i].Near : lines[i].Far, p1 = forward ? lines[i].Far : lines[i].Near;
            Write(p, p0 * p.Width0, p1 * p.Width1);
        }
        if (Applied) return;
        // First time: hand Pathfinding the copies.
        if (Item.item is ParsedRoadList list)
        {
            var copy = (ParsedRoadList)Copy.Invoke(list, null)!;
            copy.Roads = pieces.OrderBy(p => list.Roads.IndexOf(p.Original)).Select(p => p.Shifted ?? p.Original).ToList();
            Item.item = copy;
        }
        else Item.item = pieces[0].Shifted ?? pieces[0].Original;
        Applied = true;
    }

    /// <summary>The far end of the item: in your lane, and in the lane the path moves to.</summary>
    public (Vector3 Home, Vector3 There) FarEnd()
    {
        Piece p = pieces.MaxBy(q => MathF.Max(q.A0, q.A1))!;
        float t = p.A1 >= p.A0 ? 1f : 0f;
        float width = t > 0.5f ? p.Width1 : p.Width0;
        return (p.Original.InterpolateLane(t, (Side)side, lane, 0f).Position,
                p.Original.InterpolateLane(t, (Side)side, lane, width).Position);
    }

    /// <summary>How far the truck really is across, 0 its own lane, 1 the other, at `at`.</summary>
    public float? Fraction(Vector3 position, float at)
    {
        foreach (var p in pieces)
        {
            if (at < MathF.Min(p.A0, p.A1) || at > MathF.Max(p.A0, p.A1) || MathF.Abs(p.A1 - p.A0) < 0.1f) continue;
            float t = Math.Clamp((at - p.A0) / (p.A1 - p.A0), 0f, 1f);
            Vector3 home = p.Original.InterpolateLane(t, (Side)side, lane, 0f).Position;
            Vector3 there = p.Original.InterpolateLane(t, (Side)side, lane, p.Width0 + (p.Width1 - p.Width0) * t).Position;
            Vector3 d = there - home;
            d.Y = 0f;
            if (d.LengthSquared() < 1f) return null;
            Vector3 me = position - home;
            me.Y = 0f;
            return Vector3.Dot(me, d) / d.LengthSquared();
        }
        return null;
    }

    /// <summary>Back at 0 everywhere from here on.</summary>
    public bool Settled(float at)
    {
        var ranges = Ranges();
        for (int i = 0; i < pieces.Count; i++)
        {
            if (ranges[i].Far < at) continue;
            if (MathF.Abs(lines[i].Near) > 0.01f || MathF.Abs(lines[i].Far) > 0.01f) return false;
        }
        return true;
    }

    /// <summary>Gives Pathfinding the map's own roads back.</summary>
    public void Restore()
    {
        if (Applied) Item.item = original;
        Applied = false;
    }

    // Fresh arrays each time rather than writing into ones a reader may be using.
    private void Write(Piece p, float start, float end)
    {
        ParsedRoad road = p.Original;
        var copy = p.Shifted ?? (ParsedRoad)Copy.Invoke(road, null)!;
        float[] ends = (side == 1 ? road.RightLaneOffsetsEnd : road.LeftLaneOffsetsEnd).ToArray();
        float[] starts = ((side == 1 ? road.RightLaneOffsetsStart : road.LeftLaneOffsetsStart) ?? ends).ToArray();
        starts[lane] += start;
        ends[lane] += end;
        if (side == 1) { copy.RightLaneOffsetsStart = starts; copy.RightLaneOffsetsEnd = ends; }
        else { copy.LeftLaneOffsetsStart = starts; copy.LeftLaneOffsetsEnd = ends; }
        p.Shifted = copy;
    }
}
