package org.firstinspires.ftc.teamcode.aimv3;

import java.util.ArrayDeque;

/**
 * Independent of vision; retains only recent raw odometry, with wrapped heading interpolation.
 */
public final class PoseHistory {
    private static final class Sample {
        final long t;
        final ShotSolver.State s;

        Sample(long t, ShotSolver.State s) {
            this.t = t;
            this.s = s;
        }
    }

    private final ArrayDeque<Sample> q = new ArrayDeque<>();

    public void clear() {
        q.clear();
    }

    public void add(long t, ShotSolver.State s) {
        if (!s.finite()) return;
        if (!q.isEmpty() && t <= q.getLast().t) return;
        q.add(new Sample(t, s));
        while (q.size() > 512 || t - q.getFirst().t > 1_000_000_000L) q.removeFirst();
    }

    public ShotSolver.State at(long t) {
        if (q.isEmpty() || t < q.getFirst().t || t > q.getLast().t) return null;
        Sample prev = q.getFirst();
        for (Sample next : q) {
            if (next.t == t) return next.s;
            if (next.t > t) {
                double a = (t - prev.t) / (double) (next.t - prev.t);
                ShotSolver.State p = prev.s, n = next.s;
                return new ShotSolver.State(p.p.mul(1 - a).add(n.p.mul(a)), Vec.wrap(p.h + a * Vec.wrap(n.h - p.h)), p.v.mul(1 - a).add(n.v.mul(a)), p.omega * (1 - a) + n.omega * a);
            }
            prev = next;
        }
        return null;
    }
}
