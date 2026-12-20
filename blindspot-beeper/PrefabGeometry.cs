using System.Numerics;

using ETS2LA.Game.Data;
using TruckLib.Models.Ppd;
using TruckLib.ScsMap;

namespace BlindSpotBeeper;

/// <summary>Places the lane curves of a junction file into the world.</summary>
internal static class PrefabGeometry
{
    // Maps the junction file's own coordinates onto the world, using two of its nodes.
    public static Func<Vector3, Vector3>? WorldTransform(ParsedPrefab prefab)
    {
        if (prefab.Prefab.Nodes.Count < 2) return null;
        var a = (Node)prefab.Prefab.Nodes[0];
        var b = (Node)prefab.Prefab.Nodes[1];
        Vector3 localA = prefab.GetControlNodeForNode(a).Position;
        Vector3 localB = prefab.GetControlNodeForNode(b).Position;

        float angle = MathF.Atan2(b.Position.Z - a.Position.Z, b.Position.X - a.Position.X)
                    - MathF.Atan2(localB.Z - localA.Z, localB.X - localA.X);
        float sin = MathF.Sin(angle), cos = MathF.Cos(angle);
        Vector3 worldA = a.Position;

        Vector3 ToWorld(Vector3 p)
        {
            Vector3 d = p - localA;
            return worldA + new Vector3(d.X * cos - d.Z * sin, d.Y, d.X * sin + d.Z * cos);
        }

        // Every other node must land where the map says it is.
        foreach (Node node in prefab.Prefab.Nodes)
        {
            Vector3 error = ToWorld(prefab.GetControlNodeForNode(node).Position) - node.Position;
            if (new Vector2(error.X, error.Z).Length() > 3f) return null;
        }
        return ToWorld;
    }

    // Smooth points along one lane curve, from its start to its end.
    public static IEnumerable<Vector3> Sample(NavCurve curve, Func<Vector3, Vector3> toWorld)
    {
        Vector3 a = curve.StartPosition, b = curve.EndPosition;
        float length = Vector3.Distance(a, b);
        Vector3 Tangent(Quaternion rotation)
        {
            Vector3 t = Vector3.Transform(Vector3.UnitZ, rotation);
            return (Vector3.Dot(t, b - a) < 0 ? -t : t) * length;
        }

        Vector3 ta = Tangent(curve.StartRotation), tb = Tangent(curve.EndRotation);
        int steps = Math.Max(2, (int)(length / 2f));
        for (int i = 0; i <= steps; i++)
        {
            float t = (float)i / steps;
            float t2 = t * t, t3 = t2 * t; // cubic Hermite
            yield return toWorld(a * (2 * t3 - 3 * t2 + 1) + ta * (t3 - 2 * t2 + t)
                               + b * (-2 * t3 + 3 * t2) + tb * (t3 - t2));
        }
    }
}
