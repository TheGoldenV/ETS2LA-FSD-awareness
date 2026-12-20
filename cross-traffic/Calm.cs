using System.Numerics;

namespace CrossTraffic;

/// <summary>
///  Keeps the overtake advice from flickering: off while you are slow or waiting, held for a
///  moment through gaps, quick to turn to "don't" and slow to turn back.
/// </summary>
public class Calm
{
    private const double Hold = 3;      // seconds advice outlives what gave rise to it
    private const double Relax = 1.5;   // seconds of better news before it is believed
    private const double Marked = 0.5;  // the strip is a spot on the road: left longer, you drive through it

    private Vector3[] slot = Array.Empty<Vector3>();
    private string text = "";
    private int level;
    private double seen = -100, betterSince = -1;
    private bool moving;

    public (Vector3[] Slot, string Text, int Level) Show(double now, float speed, Vector3[] newSlot, string newText, int newLevel)
    {
        moving = speed > (moving ? 20f : 30f) / 3.6f;
        if (!moving)
        {
            (slot, text, level, seen, betterSince) = (Array.Empty<Vector3>(), "", 0, -100, -1);
            return (slot, text, level);
        }

        if (newText.Length == 0)
        {
            if (now - seen > Marked) slot = Array.Empty<Vector3>();
            if (now - seen > Hold) (text, level) = ("", 0);
            return (slot, text, level);
        }

        seen = now;
        bool better = level == 2 && newLevel < 2;
        if (!better) betterSince = -1;
        else if (betterSince < 0) betterSince = now;
        if (better && now - betterSince < Relax)
        {
            slot = newSlot; // the words wait, the strip keeps up with the traffic
            return (slot, text, level);
        }

        (slot, text, level, betterSince) = (newSlot, newText, newLevel, -1);
        return (slot, text, level);
    }
}
