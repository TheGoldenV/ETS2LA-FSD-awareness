using System.Collections.Concurrent;
using System.Numerics;

using ETS2LA.Backend.Events;
using ETS2LA.Game.SDK;
using ETS2LA.Game.Telemetry;
using ETS2LA.Logging;

namespace BlindSpotBeeper;

/// <summary>Metres ahead of the truck's origin to the middle of the gap, in the lane on Side.</summary>
internal sealed record Gap(int Side, float Middle, float Length, bool Open);

/// <summary>Reads the game data both plugins use.</summary>
internal static class Rig
{
    /// <summary>Side held back by the lane-change hold, so the warning stays up meanwhile.</summary>
    public static volatile int HeldSide = 0;

    /// <summary>Side Auto Overtake wants to move back to; the merge helper finds the gap and holds there.</summary>
    public static volatile int ReturnSide = 0;

    /// <summary>Where Auto Overtake expects to come back in, shown while it is still passing.</summary>
    public static volatile Gap? PassGap = null;

    /// <summary>Headlines of the Auto Overtake and Merge Helper windows, for the visualization.</summary>
    public static volatile string OvertakeLine = "", MergeLine = "";

    /// <summary>Side of an indicator put on early for a turn, so nobody takes it for a lane change.</summary>
    public static volatile int TurnSignal = 0;

    /// <summary>Two-Way Overtake has the path over in the other direction's lane.</summary>
    public static volatile bool PassingOpposite = false;

    /// <summary>Lane Change Guard is keeping a lane change waiting.</summary>
    public static volatile bool GuardHolding = false;

    /// <summary>What the merge helper is doing, shown in the window.</summary>
    public static volatile string MergeStatus = "";

    /// <summary>What Queue push is doing (or why not), shown under the merge helper's lines.</summary>
    public static volatile string PushLine = "";

    /// <summary>What the steering limiter is doing.</summary>
    public static volatile string GuardLine = "";
    /// <summary>For the recordings: what lane assist asks the wheel for, and where the green line is.</summary>
    public static float LaneAssistAsks;
    public static CrossTraffic.LaneSight Sight = new(99f, 1f, 0f, 0f);
    public static volatile string WrongLine = "";
    public static volatile string DesireLine = "";
    public static volatile string ShoulderLine = "";

    /// <summary>Why Cross traffic is on a pedal just now, for the "why" lines.</summary>
    public static volatile string PedalWhy = "";

    /// <summary>Cars came at you in the lane right beside you a moment ago, so it is the other direction's.</summary>
    public static volatile bool OncomingLeft = false, OncomingRight = false;

    /// <summary>The gap the merge helper is waiting for, shown on the road and in the window.</summary>
    public static volatile Gap? Gap = null;

    // Which way each vehicle has been moving.
    private static readonly ConcurrentDictionary<int, (Vector3 At, long Time, Vector3 Going)> tracks = new();

    private static void Track()
    {
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        if (traffic == null) return;

        long now = Environment.TickCount64;
        foreach (var vehicle in traffic.vehicles)
        {
            if (vehicle.Position == Vector3.Zero) continue;
            // New, or the slot now holds a different vehicle.
            if (!tracks.TryGetValue(vehicle.id, out var last) || now - last.Time > 2000
                || Vector3.Distance(last.At, vehicle.Position) > 80f)
            {
                tracks[vehicle.id] = (vehicle.Position, now, Vector3.Zero);
                continue;
            }
            Vector3 moved = vehicle.Position - last.At;
            if (moved.Length() > 0.5f) tracks[vehicle.id] = (vehicle.Position, now, Vector3.Normalize(moved));
            else if (now - last.Time > 1000) tracks[vehicle.id] = (last.At, now, last.Going); // standing still
        }
    }

    /// <summary>Logs a line and hands it to Cross Traffic's recorder.</summary>
    /// <summary>Your own foot on the throttle: your key, or what the game reports less what ETS2LA sends.</summary>
    public static float YourThrottle(GameTelemetryData data) =>
        ThrottleKey.Down() ? 1f : MathF.Max(0f, data.truckFloat.userThrottle - MathF.Max(OutputWatch.Throttle(), OutputWatch.Total()));

    /// <summary>The same for your brake, 0 to 1.</summary>
    public static float YourBrake(GameTelemetryData data) => BrakeKey.Down() ? 1f : MathF.Max(0f, data.truckFloat.userBrake - OutputWatch.Brake());

    public static void Report(string line)
    {
        Logger.Info(line);
        Events.Current.Publish<string>("Tgv.Note", line);
    }

    /// <summary>Your speed in m/s. Standing still, the game's value flickers either side of zero.</summary>
    public static float Speed(GameTelemetryData data) =>
        MathF.Abs(data.truckFloat.speed) < 0.3f ? 0f : data.truckFloat.speed;

    /// <summary>Last seen moving against the way you face. Never moved counts as no.</summary>
    public static bool Oncoming(int id, Unit truck)
    {
        float angle = truck.Heading * MathF.Tau;
        return tracks.TryGetValue(id, out var track)
               && Vector3.Dot(track.Going, new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle))) < -0.5f;
    }

    /// <summary>1 last seen moving your way, -1 the other way, 0 not seen moving (parked, or new).</summary>
    public static int Way(int id, Unit truck)
    {
        if (!tracks.TryGetValue(id, out var track) || track.Going == Vector3.Zero) return 0;
        float dot = Vector3.Dot(track.Going, Forward(truck));
        return dot > 0.5f ? 1 : dot < -0.5f ? -1 : 0;
    }

    /// <summary>Side a trailer is about to sweep into a vehicle, shown in the window.</summary>
    public static volatile int CutIn = 0;

    public static int Blinker(GameTelemetryData data)
    {
        bool left = data.truckBool.blinkerLeftActive;
        bool right = data.truckBool.blinkerRightActive;
        return left == right ? 0 : left ? -1 : 1; // both = hazards
    }

    public static List<Unit> Read(GameTelemetryData data)
    {
        Track();
        var rig = new List<Unit>();

        int truckWheels = Math.Clamp(data.configUI.truckWheelCount, 0, 16);
        if (truckWheels == 0) return rig;

        rig.Add(Geometry.Truck(
            data.truckPlacement.coordinate.ToVector3(),
            (float)data.truckPlacement.rotation.X,
            data.configVector.truckWheelPositions.Take(truckWheels),
            -data.configVector.truckHookPosition.Z));

        foreach (var trailer in data.trailers)
        {
            int wheels = Math.Clamp(trailer.comUI.wheelCount, 0, 16);
            if (!trailer.comBool.attached || wheels == 0) continue;

            rig.Add(Geometry.Trailer(
                trailer.comDouble.worldPosition,
                trailer.comDouble.worldRotation.X,
                trailer.comVector.hookPosition,
                trailer.comVector.wheelPositions.Take(wheels)));
        }

        return rig;
    }

    /// <summary>Queued or driving behind you, however the angle of your cab makes it look.</summary>
    public static bool Following(List<Unit> rig, int id, BaseVehicle part)
    {
        var corners = part.GetCornersOnGround();
        Vector3 axis = corners[3] - corners[0];
        // The way it was last seen moving; standing since we met it, assume your way.
        Vector3 hint = tracks.TryGetValue(id, out var track) && track.Going != Vector3.Zero ? track.Going : Forward(rig[0]);
        if (Vector3.Dot(axis, hint) < 0) axis = -axis;
        return Geometry.Follows(rig, part.Position, axis, part.Size.Z);
    }

    private static Vector3 Forward(Unit unit)
    {
        float angle = unit.Heading * MathF.Tau;
        return new Vector3(-MathF.Sin(angle), 0, -MathF.Cos(angle));
    }

    public static bool ComingUp(List<Unit> rig, float mySpeed, TrafficVehicle vehicle, int side, int lanes = 1) =>
        tracks.TryGetValue(vehicle.id, out var track)
        && Geometry.ComingUp(rig, vehicle.Position, track.Going, vehicle.Size.Z, vehicle.speed - mySpeed, side, lanes);

    /// <param name="ignoreAbove">Skips vehicles faster than this, m/s.</param>
    /// <param name="lanes">How many lanes over to look.</param>
    /// <param name="comingUp">Also count faster ones further back that would arrive mid-change.</param>
    public static bool Occupied(List<Unit> rig, float mySpeed, int side, float ignoreAbove = float.MaxValue, int lanes = 1,
                                bool comingUp = true)
    {
        TrafficData? traffic = TrafficProvider.Current.GetCurrentTrafficData();
        if (traffic == null || rig.Count == 0) return false;

        foreach (var vehicle in traffic.vehicles)
        {
            if (vehicle.Position == Vector3.Zero) continue; // empty slot
            if (Oncoming(vehicle.id, rig[0])) continue;     // the other direction is not a blind spot
            if (vehicle.speed > ignoreAbove) continue;

            if (comingUp && ComingUp(rig, mySpeed, vehicle, side, lanes)) return true;

            float behind = Geometry.BehindReach(vehicle.speed, mySpeed);
            float reach = Geometry.SideReach(lanes);
            if (Geometry.InBlindSpot(rig, vehicle.Position, vehicle.Size.Z, side, behind, reach)
                && !Following(rig, vehicle.id, vehicle))
                return true;

            foreach (var trailer in vehicle.trailers)
            {
                // Its trailer goes where it does: a queued lorry is judged by its cab.
                if (trailer.Position != Vector3.Zero &&
                    Geometry.InBlindSpot(rig, trailer.Position, trailer.Size.Z, side, behind, reach)
                    && !Following(rig, vehicle.id, vehicle))
                    return true;
            }
        }

        return false;
    }
}
