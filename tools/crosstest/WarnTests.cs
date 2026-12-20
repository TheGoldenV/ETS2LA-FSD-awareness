using System.Numerics;
using CrossTraffic;

static class WarnTests
{
    public static void Run(Action<string, bool> check)
    {
        Vector3 P(float x, float z) => new(x, 0, z);
        Self Me(float speed, float turn = 0) => new(P(0, 0), P(0, -1), speed, turn);     // heading north, left is -x
        Body Car(float x, float z, float vx, float vz) => new(1, P(x, z), P(vx, vz), 0, 4.5f, vx == 0 && vz == 0 ? P(0, 1) : P(vx, vz));

        // 12 Dec: 8 of 13 warnings were for standing vehicles 5-28 m to the side while turning, no lane to go by.
        foreach (float side in new[] { -6f, -12f, -25f })
            check($"turning left at 33 km/h, standing vehicle {-side:F0} m to the left, 35 m ahead: no warning",
                  Aeb.Predict(Me(9f, -0.72f), new[] { Car(side, -35, 0, 0) }) == null);
        check("turning left slowly, standing vehicle 15 m to the left: no warning", Aeb.Predict(Me(4f, -0.7f), new[] { Car(-15f, -4, 0, 0) }) == null);
        check("turning very gently, standing vehicle dead ahead: still warned", Aeb.Predict(Me(9f, -0.05f), new[] { Car(0, -22, 0, 0) }) is { Seconds: < 3f });
        check("turning, standing vehicle just ahead on the arc: still warned", Aeb.Predict(Me(5f, -0.3f), new[] { Car(-0.5f, -5, 0, 0) }) != null);
        // A moving vehicle crossing in front is judged as before.
        check("turning left, a moving car crossing in front: still warned", Aeb.Predict(Me(6f, -0.35f), new[] { Car(-4.5f, -30, 0, 12) }) != null);
    }
}
