package org.firstinspires.ftc.teamcode.aim;

import java.util.function.DoubleUnaryOperator;

/**
 * Shoot-on-the-move via a VIRTUAL TARGET.
 *
 * Idea: the ball inherits the shooter's velocity. If the shot takes t seconds, the ball drifts v_s * t with the robot,
 * so we pretend the target is at  T' = T - v_s * t  and fire the ordinary STATIONARY shot at T'.
 * Distance to T' picks hood/RPM from your normal tables; bearing to T' is the heading to hold.
 *
 * t depends on the distance to T', which depends on t, so we iterate a few times (converges fast).
 * Latency (loop + feeder + servo) is handled by predicting where the shooter will be at launch.
 *
 * Works for hood-only, velocity-only, or both: the compensator never looks at how the table is built.
 */
public final class ShotCompensator {
    public double latencyS = 0.10;     // time from "fire" decision to ball leaving the shooter
    public int iterations = 5;
    public double maxLeadIn = 60.0;    // clamp on how far T' may move from T (sanity limit vs bad velocity data)

    public static final class Solution {
        public double aimX, aimY;      // virtual target (field, in)
        public double distanceIn;      // predicted shooter -> virtual target: use as table key
        public double tofS;
        public double leadIn;          // |T' - T|
        public boolean converged;
    }

    /**
     * @param sx,sy   shooter exit position now (field)
     * @param vsx,vsy shooter velocity now (field) = robot velocity + omega x offset
     * @param tx,ty   real (static) aim point
     * @param tof     distance(in) -> time of flight (s)
     */
    public Solution solve(double sx, double sy, double vsx, double vsy,
                          double tx, double ty, DoubleUnaryOperator tof) {
        double px = sx + vsx * latencyS, py = sy + vsy * latencyS;   // shooter position at launch
        Solution out = new Solution();
        double t = tof.applyAsDouble(Math.hypot(tx - px, ty - py));
        double vtx = tx, vty = ty;
        for (int i = 0; i < iterations; i++) {
            double lx = vsx * t, ly = vsy * t;
            double lead = Math.hypot(lx, ly);
            if (lead > maxLeadIn) { lx *= maxLeadIn / lead; ly *= maxLeadIn / lead; }
            vtx = tx - lx; vty = ty - ly;
            double tNew = tof.applyAsDouble(Math.hypot(vtx - px, vty - py));
            out.converged = Math.abs(tNew - t) < 1e-3;
            t = tNew;
            if (out.converged) break;
        }
        out.aimX = vtx; out.aimY = vty;
        out.distanceIn = Math.hypot(vtx - px, vty - py);
        out.tofS = t;
        out.leadIn = Math.hypot(vtx - tx, vty - ty);
        return out;
    }
}
