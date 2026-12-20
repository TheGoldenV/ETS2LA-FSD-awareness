using CrossTraffic;

static class QueuePushTests
{
    // 12 Dec 16:10: stopped queue in the lane, left lane at 6 m/s, cars about 20 m apart.
    static List<PushCar> Queue(float gap) => new()
    {
        new(gap + 7f, 0.4f, 0f, 13.9f), new(gap + 25f, 0.5f, 0f, 12f), new(-15f, 0.1f, 0f, 4.3f),
        new(-12f, -4.3f, 6f, 4.6f), new(8f, -4.3f, 6.4f, 4.8f), new(28f, -4f, 6.4f, 4f),
    };

    static PushView V(double t, float speed, List<PushCar> cars, float offset = 0f, float heading = 0f, bool you = false, bool on = true) =>
        new(t, true, on, speed, -0.185f, you, 16f, offset, heading, 0f, cars);

    public static void Run(Action<string, bool> check)
    {
        check("queue: blocker found, gap to its rear", QueuePush.Blocker(Queue(10f)) is float g && MathF.Abs(g - 10f) < 0.1f);

        var q = new QueuePush();
        var o = q.Step(V(0, 0f, Queue(3f)));
        check("queue push: 3 m from the trailer, too close, says so and does not touch the pedals", !o.Owns && o.Note != null && o.Note.Contains("too close"));
        check("queue push: only says it once", !q.Step(V(0.1, 0f, Queue(3f))).Owns && q.Step(V(0.2, 0f, Queue(3f))).Note == null);

        q = new QueuePush();
        var still = new List<PushCar> { new(10f, 0.4f, 0f, 13.9f), new(-12f, -4.3f, 0f, 4.6f), new(8f, -4.3f, 0f, 4.6f) };
        check("queue push: left lane stopped too, does nothing", !q.Step(V(0, 0f, still)).Owns);

        q = new QueuePush();
        check("queue push: switched off, does nothing", !q.Step(V(0, 0f, Queue(10f), on: false)).Owns);

        q = new QueuePush();
        var held = q.Step(V(0, 0f, Queue(10f)));
        check("queue push: stopped with room, holds the brake while it waits", held.Owns && held.Pedal > 0f && held.Steer == null);
        check("queue push: still waiting at 3 s", q.Step(V(3, 0f, Queue(10f))).Steer == null);
        var go = q.Step(V(5.2, 0f, Queue(10f)));
        check("queue push: after 5 s it pushes, steering on", go.Steer != null && go.Owns && q.Now == QueuePush.State.Pushing);
        check("queue push: first move is throttle, not brake", go.Pedal < 0f);

        q = new QueuePush();
        var beside = Queue(10f); beside[3] = new(-3f, -4.3f, 6f, 4.6f);  // a car level with the cab
        q.Step(V(0, 0f, beside));
        var wait = q.Step(V(6, 0f, beside));
        check("queue push: a car level with the cab, waits for it to pass", wait.Steer == null && wait.Pedal > 0f && q.Now == QueuePush.State.Idle);

        // 15 Dec 19:33: the lane on the left was oncoming (cars at -5 to -10 m/s along our heading) and it pushed into it,
        // because a same-way car had passed there seconds before.
        var oncomingCar = new PushCar(6f, -5.0f, -5.3f, 4.6f);
        q = new QueuePush();
        q.Step(V(0, 0f, Queue(10f)));                                              // same-way traffic seen: flowing
        var withOpp = Queue(10f); withOpp.Add(oncomingCar);
        var opp1 = q.Step(V(1, 0f, withOpp));
        check("queue push: an oncoming car in the left lane, nothing happens", !opp1.Owns && q.Status.Contains("oncoming"));
        PushOut opp2 = default;
        for (double u = 2; u < 28; u += 0.1) opp2 = q.Step(V(u, 0f, Queue(10f)));   // same-way cars again, oncoming gone for 26 s
        check("queue push: still not pushing 26 s after the last oncoming car", !opp2.Owns && q.Now == QueuePush.State.Idle);
        for (double u = 28; u < 44; u += 0.1) opp2 = q.Step(V(u, 0f, Queue(10f)));
        check("queue push: 30 s with no oncoming car, same-way traffic moving: it may push again", q.Now == QueuePush.State.Pushing);
        q = new QueuePush();
        q.Step(V(0, 0f, Queue(10f))); q.Step(V(5.5, 0f, Queue(10f)));
        check("queue push: about to push", q.Now == QueuePush.State.Pushing);
        var meet = q.Step(V(6, 1f, withOpp));
        check("queue push: an oncoming car shows up while pushing: lets go", q.Now == QueuePush.State.Easing && meet.Note != null && meet.Note.Contains("oncoming"));
        check("queue push: oncoming test: cars right behind or in our own lane are not oncoming",
              !QueuePush.Opposing(new PushCar(-20f, -0.8f, 4f, 4f)) && !QueuePush.Opposing(new PushCar(6f, -5f, 5f, 4f)) && QueuePush.Opposing(oncomingCar));
        // A working traffic light ahead: the queue is its red light.
        q = new QueuePush();
        var lit = new PushView(0, true, true, 0f, -0.185f, false, 16f, 0f, 0f, 0f, Queue(10f), 999f, true);
        var l1 = q.Step(lit);
        var l2 = q.Step(lit with { Now = 6 });
        check("queue push: traffic light ahead: no stand-off, no push", !l1.Owns && !l2.Owns && q.Status.Contains("traffic light"));
        q = new QueuePush();
        var coming2 = new List<PushCar> { new(44f, 0.4f, 0f, 13.9f), new(-12f, -4.3f, 6f, 4.6f), new(8f, -4.3f, 6f, 4.6f) };
        check("queue push: traffic light ahead: does not brake early for the stand-off",
              !q.Step(new PushView(0, true, true, 8f, -0.185f, false, 16f, 0f, 0f, 0f, coming2, 999f, true)).Owns);

        // The lane we started in is kept once the cab is over the line.
        var mapLane = new List<System.Numerics.Vector3[]> { new[] { new System.Numerics.Vector3(0, 0, 10), new System.Numerics.Vector3(0, 0, -150) } };
        var startLane = LanePath.Follow(mapLane, new System.Numerics.Vector3(0, 0, 0), new System.Numerics.Vector3(0, 0, -1), 100f);
        var mem = new LaneMemory();
        check("lane memory: live lane passes through", startLane != null && ReferenceEquals(mem.Pick(startLane, false, 0, default), startLane));
        var over = new System.Numerics.Vector3(-2.4f, 0, -4f);
        check("lane memory: pushing, map lane gone, keeps ours", ReferenceEquals(mem.Pick(null, true, 1, over), startLane));
        check("lane memory: pushing, a different lane showing, still ours", ReferenceEquals(mem.Pick(LanePath.Follow(new List<System.Numerics.Vector3[]> { new[] { new System.Numerics.Vector3(-4f, 0, 10), new System.Numerics.Vector3(-4f, 0, -150) } }, new System.Numerics.Vector3(-4f, 0, 0), new System.Numerics.Vector3(0, 0, -1), 100f), true, 2, over), startLane));
        check("lane memory: offset is measured on it", startLane!.Locate(over) is { } loc && MathF.Abs(loc.Side + 2.4f) < 0.05f);
        check("lane memory: standing, lost, still beside it, keeps", ReferenceEquals(mem.Pick(null, false, 5, new System.Numerics.Vector3(-1.2f, 0, 0)), startLane));
        check("lane memory: standing, lost, far from it, drops", mem.Pick(null, false, 6, new System.Numerics.Vector3(-9f, 0, 0)) == null);
        check("lane memory: forgets after 30 s", mem.Pick(null, false, 40, default) == null);

        // The status line the windows show.
        q = new QueuePush();
        q.Step(V(0, 8f, new List<PushCar> { new(-12f, -4.3f, 6f, 4.6f) }));
        check("status: nothing stopped in your lane", q.Status.Contains("no stopped vehicle"));
        q = new QueuePush();
        q.Step(V(0, 0f, still));
        check("status: left lane not moving", q.Status.Contains("left lane is not moving"));
        q = new QueuePush();
        q.Step(V(0, 0f, Queue(10f), on: false));
        check("status: switched off", q.Status.StartsWith("off"));
        q = new QueuePush();
        q.Step(V(0, 0f, Queue(3f)));
        check("status: too close", q.Status.Contains("too close"));
        q = new QueuePush();
        q.Step(V(0, 0f, Queue(10f)));
        check("status: waiting, then pushing", q.Status.Contains("waiting"));
        q.Step(V(5.2, 0f, Queue(10f)));
        check("status: pushing", q.Status.StartsWith("pushing"));
        q = new QueuePush();
        q.Step(V(0, 0f, Queue(10f), you: true));
        check("status: you are driving", q.Status.Contains("you are driving"));

        // Drive it: the truck turns by gain x steer, at 1.6 m/s; the lane runs straight.
        q = new QueuePush();
        float y = 0f, phi = 0f; double t = 0; float travelled = 0, clearAt = -1;
        PushOut r = default;
        for (; t < 60; t += 0.05)
        {
            r = q.Step(V(t, t < 6 ? 0f : 1.6f, Queue(10f), y, -phi));
            if (r.Steer is float s && t >= 6)
            {
                float k = -0.185f * s;                  // curvature, right positive
                phi += k * 1.6f * 0.05f;
                y += 1.6f * MathF.Sin(phi) * 0.05f;
                travelled += 1.6f * MathF.Cos(phi) * 0.05f;
                if (y < -2.9f && clearAt < 0) clearAt = travelled;
            }
            if (Environment.GetEnvironmentVariable("QP") == "1" && ((int)(t * 20)) % 40 == 0) Console.WriteLine($"  t={t:F1} y={y:F2} phi={phi:F2} fwd={travelled:F1} steer={r.Steer:F2} state={q.Now}");
            if (q.Now == QueuePush.State.Idle && t > 8) break;
        }
        check($"queue push: crosses to the left lane ({y:F1} m)", y < -3.3f);
        check($"queue push: cab is clear sideways of the trailer within the 10 m of room ({clearAt:F1} m)", clearAt > 0 && clearAt < 8.5f);
        check($"queue push: ends straight and hands back ({phi:F2} rad)", MathF.Abs(phi) < 0.25f && q.Now == QueuePush.State.Idle);

        // 15 Dec 19:09: across, ETS2LA's route (still in the lane we left) signalled right and steered back next to
        // the queue. It now holds the new lane until the queue we left is passed.
        var queueCar = new PushCar(-6f, 4.2f, 0f, 4.7f);          // a stopped car in the lane we left, level with the trailer
        (QueuePush Q, double T, float Y, float Phi) Run(List<PushCar> cars)
        {
            var qq = new QueuePush(); double tt = 0; float yy = 0, pp = 0;
            for (; tt < 90; tt += 0.05)
            {
                var rr = qq.Step(new PushView(tt, true, true, tt < 6 ? 0f : 1.6f, -0.185f, false, 16f, yy, -pp, 0f, cars));
                if (rr.Steer is float ss && tt >= 6) { pp += -0.185f * ss * 1.6f * 0.05f; yy += 1.6f * MathF.Sin(pp) * 0.05f; }
                if (qq.Now == QueuePush.State.Staying || qq.Now == QueuePush.State.Easing && tt > 8) break;
            }
            return (qq, tt, yy, pp);
        }
        var withQueue = Queue(10f); withQueue.Add(queueCar);
        var stay = Run(withQueue);
        check("queue push: across the lane, it stays in the left lane instead of handing back", stay.Q.Now == QueuePush.State.Staying && stay.Y < -3.3f);
        check("queue push: and says so", stay.Q.Status.Contains("holding the left lane"));
        // 20 s later, the queue still beside the rig, junction far: still holding, still steering.
        var qh = stay.Q; double th = stay.T; PushOut ho = default; float yh = stay.Y, ph = stay.Phi;
        for (int i = 0; i < 400; i++)
        {
            th += 0.05;
            ho = qh.Step(new PushView(th, true, true, 1.6f, -0.185f, false, 16f, yh, -ph, 0f, withQueue));
            if (ho.Steer is float sh) { ph += -0.185f * sh * 1.6f * 0.05f; yh += 1.6f * MathF.Sin(ph) * 0.05f; }
        }
        check("queue push: queue still beside after 20 s: still holding the lane, steering", qh.Now == QueuePush.State.Staying && ho.Steer != null && !ho.Owns && MathF.Abs(yh + 4f) < 1.2f);
        // The queue is passed (nothing beside any more): lets go after 1.5 s, not before.
        var clear = Queue(10f);
        PushOut co = default; int stepsToLetGo = 0;
        for (int i = 0; i < 80 && qh.Now == QueuePush.State.Staying; i++) { th += 0.05; co = qh.Step(new PushView(th, true, true, 1.6f, -0.185f, false, 16f, yh, -ph, 0f, clear)); stepsToLetGo++; }
        check($"queue push: queue passed, lets go after about 1.5 s ({stepsToLetGo * 0.05:F2} s)", qh.Now == QueuePush.State.Easing && stepsToLetGo is > 25 and < 40 && co.Note != null && co.Note.Contains("queue passed"));
        // A junction on the route close ahead: the route has it back.
        var nearJunction = Run(withQueue);
        var qj = nearJunction.Q;
        var jo = qj.Step(new PushView(nearJunction.T + 0.05, true, true, 1.6f, -0.185f, false, 16f, nearJunction.Y, -nearJunction.Phi, 0f, withQueue, 45f));
        check("queue push: junction 45 m ahead, hands back to the route", qj.Now == QueuePush.State.Easing && jo.Note != null && jo.Note.Contains("junction"));
        // You steer: let go at once.
        var qy = Run(withQueue).Q;
        qy.Step(new PushView(200, true, true, 1.6f, -0.185f, true, 16f, -4f, 0f, 0f, withQueue));
        check("queue push: you steer while it holds the lane, it lets go", qy.Now == QueuePush.State.Easing);
        // 90 s is the limit.
        var q90 = Run(withQueue);
        q90.Q.Step(new PushView(q90.T + 91, true, true, 1.6f, -0.185f, false, 16f, -4f, 0f, 0f, withQueue));
        check("queue push: still holding after 90 s, lets go", q90.Q.Now == QueuePush.State.Easing);
        // Level-with-rig test for the queue itself.
        check("queue beside: stopped car 4 m right, beside the trailer", QueuePush.QueueBeside(new PushCar(-10f, 4f, 0f, 4.7f), 16f));
        check("queue beside: a stopped car well behind the rig is passed", !QueuePush.QueueBeside(new PushCar(-30f, 4f, 0f, 4.7f), 16f));
        check("queue beside: a car moving in that lane is no queue", !QueuePush.QueueBeside(new PushCar(-10f, 4f, 9f, 4.7f), 16f));
        check("queue beside: a stopped car in our own lane is not beside", !QueuePush.QueueBeside(new PushCar(-10f, 0.5f, 0f, 4.7f), 16f));

        q = new QueuePush();
        q.Step(V(0, 0f, Queue(10f))); q.Step(V(5.5, 0f, Queue(10f)));
        var you = q.Step(V(6, 1f, Queue(10f), 0f, 0f, you: true));
        check("queue push: you steer, it lets go at once", q.Now == QueuePush.State.Easing && you.Note != null && you.Note.Contains("you took over"));

        // Blocked by the very vehicle it is passing: holds, then gives up.
        q = new QueuePush();
        q.Step(V(0, 0f, Queue(10f))); q.Step(V(5.5, 0f, Queue(10f)));
        var tight = Queue(0.5f); // closed right up while the cab is still beside it
        PushOut b = default;
        for (double u = 6; u < 14; u += 0.1) b = q.Step(V(u, 0.5f, tight, -0.5f, 0f));
        check("queue push: 0.5 m to the trailer with the cab still beside it, holds then lets go", q.Now != QueuePush.State.Pushing);

        // Stand-off while still driving.
        q = new QueuePush();
        var coming = new List<PushCar> { new(44f, 0.4f, 0f, 13.9f), new(-12f, -4.3f, 6f, 4.6f), new(8f, -4.3f, 6f, 4.6f) };
        var brakeOut = q.Step(V(0, 8f, coming));
        check($"queue push: coming up to a dead queue at 29 km/h, brakes to stop short (pedal {brakeOut.Pedal:F2})", brakeOut.Owns && brakeOut.Pedal > 0f);
        check("queue push: far away and slow, cruise control drives", !new QueuePush().Step(V(0, 2f, new List<PushCar> { new(60f, 0.4f, 0f, 5f), new(8f, -4.3f, 6f, 4.6f) })).Owns);
        q = new QueuePush();
        var rolled = q.Step(V(0, 3f, new List<PushCar> { new(11f, 0.4f, 0f, 5f), new(8f, -4.3f, 6f, 4.6f) }));
        check("queue push: already at the stand-off distance and moving: no braking", !rolled.Owns);
    }
}
