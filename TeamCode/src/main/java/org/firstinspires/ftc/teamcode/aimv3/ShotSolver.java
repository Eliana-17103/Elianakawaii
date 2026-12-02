package org.firstinspires.ftc.teamcode.aimv3;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

public final class ShotSolver {
    public static final double G = 386.09;

    public static final class State {
        public final Vec p, v, a;
        public final double h, omega, alpha;

        public State(Vec p, double h, Vec v, double omega) {
            this(p, h, v, omega, new Vec(0, 0, 0), 0);
        }

        public State(Vec p, double h, Vec v, double omega, Vec a, double alpha) {
            this.p = p;
            this.h = h;
            this.v = v;
            this.omega = omega;
            this.a = a;
            this.alpha = alpha;
        }

        public boolean finite() {
            return p.finite() && v.finite() && Double.isFinite(h) && Double.isFinite(omega) && a.finite() && Double.isFinite(alpha);
        }
    }

    public static final class Solution {
        public double heading, distance, rpm, hood, tof, descent, lead, error, arm, impactProxy;
        public boolean valid;
        public String reason = "not solved";
        public Vec entry;
    }

    /**
     * Use measured stationary range/time to infer horizontal and vertical release speed. Ideal gravity only.
     */
    private static double[] flight(Calibration c, double d, double targetZ) {
        double t = c.tof.get(d), vh = d / t, vz = (c.referenceZ - c.releaseZ) / t + .5 * G * t;
        double disc = vz * vz - 2 * G * (targetZ - c.releaseZ);
        if (disc <= 0 || vz - G * t >= 0)
            return null; // calibration itself must be on falling branch
        double actual = (vz + Math.sqrt(disc)) / G;
        return new double[]{actual, vh, vz};
    }

    private static final class Eval {
        double residual, heading, t, vh, vz, lead;
        Vec exit, velocity;
    }

    private static Eval evaluate(State s, Vec target, Calibration c, double d, boolean sotm) {
        double[] f = flight(c, d, target.z);
        if (f == null) return null;
        double t = f[0], h = Math.atan2(target.y - s.p.y, target.x - s.p.x) - SHOOTER_YAW;
        Vec origin = s.p.add(sotm ? s.v.mul(RELEASE_DELAY).add(s.a.mul(.5 * RELEASE_DELAY * RELEASE_DELAY)) : new Vec(0, 0, 0));
        Vec releaseV = s.v.add(s.a.mul(RELEASE_DELAY));
        double releaseOmega = s.omega + s.alpha * RELEASE_DELAY;
        Vec exit = null, inherit = null, delta = null;
        boolean done = false;
        // Jointly solve the rotated shooter offset, shooter velocity at release, and target bearing.
        for (int i = 0; i < HEADING_ITERS; i++) {
            Vec r = new Vec(SHOOTER.x, SHOOTER.y, 0).yaw(h);
            exit = origin.add(r).add(new Vec(0, 0, c.releaseZ));
            inherit = sotm ? releaseV.add(new Vec(-releaseOmega * r.y, releaseOmega * r.x, 0)) : new Vec(0, 0, 0);
            delta = target.sub(exit).sub(inherit.mul(t));
            if (delta.xy() < 1e-6) return null;
            double next = Vec.wrap(Math.atan2(delta.y, delta.x) - SHOOTER_YAW);
            if (Math.abs(Vec.wrap(next - h)) < 1e-7) {
                done = true;
                break;
            }
            h = next;
        }
        if (!done) return null;
        Eval e = new Eval();
        e.heading = h;
        e.t = t;
        e.vh = f[1];
        e.vz = f[2];
        e.exit = exit;
        e.residual = delta.xy() - f[1] * t;
        e.lead = inherit.xy() * t;
        e.velocity = new Vec(f[1] * Math.cos(h + SHOOTER_YAW), f[1] * Math.sin(h + SHOOTER_YAW), f[2] - G * t).add(inherit);
        return e;
    }

    /**
     * Full solve: with outward optimization latched, a complete grid pass (searchFull); otherwise the cell center.
     */
    public static Solution solve(State s, HiveGeometry.Cell cell, Calibration c, double radius, boolean sotm) {
        return outward() ? searchFull(s, cell, c, radius, sotm) : solve(s, cell, c, radius, sotm, null);
    }

    /**
     * One cheap solve: the cached outward point if it is still clear and valid, else the cell center.
     * The grid itself is only searched by searchSlice (spread over loops by ShotPipeline).
     */
    public static Solution solve(State s, HiveGeometry.Cell cell, Calibration c, double radius, boolean sotm, Vec cachedUV) {
        Solution preview = new Solution();
        preview.entry = cell.center;
        preview.heading = geometricHeading(s, cell.center);
        preview.distance = cell.center.sub(s.p.add(new Vec(SHOOTER.x, SHOOTER.y, 0).yaw(preview.heading))).xy();
        if (!s.finite()) {
            preview.reason = "invalid odometry";
            return preview;
        }
        if (c == null) {
            preview.reason = "no calibration profile";
            return preview;
        }
        if (Math.abs(c.releaseZ - SHOOTER.z) > .5) {
            preview.reason = "calibration exit height mismatch";
            return preview;
        }
        if (cachedUV != null && cachedUV.finite() && HiveGeometry.clearance(cachedUV.x, cachedUV.y) >= radius + MARGIN) {
            Solution cached = solvePoint(s, cell, cell.point(cachedUV.x, cachedUV.y), c, radius, sotm);
            if (cached.valid) return cached; // otherwise re-solve center immediately
        }
        if (HiveGeometry.clearance(0, 0) < radius + MARGIN) {
            preview.reason = "ball does not fit the opening";
            return preview;
        }
        Solution center = solvePoint(s, cell, cell.center, c, radius, sotm);
        if (center.valid) return center;
        preview.reason = center.reason;
        return preview; // invalid: keep the geometric heading so the robot still turns sensibly
    }

    /**
     * A complete grid pass in one call (tests, Autonomous planning). Same result as running searchSlice to completion.
     */
    public static Solution searchFull(State s, HiveGeometry.Cell cell, Calibration c, double radius, boolean sotm) {
        Search pass = new Search();
        searchSlice(pass, s, cell, c, radius, sotm, Long.MAX_VALUE);
        return solve(s, cell, c, radius, sotm, pass.bestUV());
    }

    /**
     * Resumable outward-grid pass (incremental search). Grid points are visited in rings outward
     * from the center; ties go to the lower row-major index. Spread over several loops under a per-loop budget.
     */
    public static final class Search {
        int k, bestIndex = -1, radiusCells = -1;
        double best = -Double.MAX_VALUE;
        Vec bestUV;
        public long started;
        public boolean done;

        public Vec bestUV() {
            return bestUV;
        }
    }

    /**
     * Continue a pass for up to budgetNs (at least one point per call). Returns true when the pass is complete;
     * bestUV() is then the winning (axis, tangent) offset, or null when no grid point was valid.
     */
    public static boolean searchSlice(Search st, State s, HiveGeometry.Cell cell, Calibration c, double radius, boolean sotm, long budgetNs) {
        if (st.done) return true;
        if (!s.finite() || c == null || Math.abs(c.releaseZ - SHOOTER.z) > .5) {
            st.done = true;
            return true;
        }
        if (st.radiusCells < 0) st.radiusCells = GRID_RADIUS;
        int n = st.radiusCells, side = 2 * n + 1;
        long t0 = System.nanoTime(), deadline = budgetNs > Long.MAX_VALUE - t0 ? Long.MAX_VALUE : t0 + budgetNs;
        boolean first = true;
        for (; st.k < side * side; st.k++) {
            if (!first && System.nanoTime() > deadline) return false;
            int[] ab = ringOrder(n, st.k);
            int a = ab[0], b = ab[1], index = (a + n) * side + (b + n);
            double u = a * GRID_STEP, v = b * GRID_STEP;
            if (HiveGeometry.clearance(u, v) < radius + MARGIN) continue;
            first = false;
            Solution candidate = solvePoint(s, cell, cell.point(u, v), c, radius, sotm);
            if (!candidate.valid) continue;
            double score = candidate.impactProxy - SCORE_A * Math.abs(u) / 1.5 - SCORE_B * Math.abs(v) / 1.5;
            if (score > st.best || (score == st.best && st.bestIndex >= 0 && index < st.bestIndex)) {
                st.best = score;
                st.bestIndex = index;
                st.bestUV = new Vec(u, v, 0);
            }
        }
        st.done = true;
        return true;
    }

    private static final java.util.Map<Integer, int[][]> RINGS = new java.util.HashMap<>();

    /**
     * k-th grid point ordered by ring (Chebyshev distance), then row-major.
     */
    static int[] ringOrder(int n, int k) {
        int[][] order = RINGS.get(n);
        if (order == null) {
            int side = 2 * n + 1;
            Integer[] idx = new Integer[side * side];
            for (int i = 0; i < idx.length; i++) idx[i] = i;
            java.util.Arrays.sort(idx, (x, y) -> {
                int rx = Math.max(Math.abs(x / side - n), Math.abs(x % side - n)), ry = Math.max(Math.abs(y / side - n), Math.abs(y % side - n));
                return rx != ry ? Integer.compare(rx, ry) : Integer.compare(x, y);
            });
            order = new int[idx.length][];
            for (int i = 0; i < idx.length; i++)
                order[i] = new int[]{idx[i] / side - n, idx[i] % side - n};
            RINGS.put(n, order);
        }
        return order[k];
    }

    private static Solution solvePoint(State s, HiveGeometry.Cell cell, Vec p, Calibration c, double radius, boolean sotm) {
        Solution out = new Solution();
        out.entry = p;
        out.reason = "no calibrated root";
        double lo = c.tof.minDistance(), hi = c.tof.maxDistance(), prevD = lo;
        Eval prev = null, root = null;
        double d = lo;
        // Scan for a bracket, then bisect. Never extrapolate or silently clamp lead.
        for (int i = 0; i <= ROOT_SCAN; i++) {
            double x = lo + (hi - lo) * i / ROOT_SCAN;
            Eval e = evaluate(s, p, c, x, sotm);
            if (e == null) {
                prev = null;
                continue;
            }
            if (Math.abs(e.residual) < ROOT_TOL) {
                root = e;
                d = x;
                break;
            }
            if (prev != null && Math.signum(prev.residual) != Math.signum(e.residual)) {
                double a = prevD, b = x;
                Eval ea = prev;
                for (int k = 0; k < BISECT_ITERS; k++) {
                    d = (a + b) / 2;
                    root = evaluate(s, p, c, d, sotm);
                    if (root == null) break;
                    if (Math.abs(root.residual) < ROOT_TOL) break;
                    if (Math.signum(root.residual) == Math.signum(ea.residual)) {
                        a = d;
                        ea = root;
                    } else b = d;
                }
                if (root != null && Math.abs(root.residual) < ROOT_ACCEPT_TOL) break;
                root = null;
            }
            prev = e;
            prevD = x;
        }
        if (root == null) return out;
        out.heading = root.heading;
        out.distance = d;
        out.tof = root.t;
        out.lead = root.lead;
        out.rpm = c.rpm.get(d);
        out.hood = c.hood.get(d);
        out.descent = Math.atan2(-root.velocity.z, root.velocity.xy());
        out.error = Vec.wrap(out.heading - (s.h + s.omega * RELEASE_DELAY + .5 * s.alpha * RELEASE_DELAY * RELEASE_DELAY));
        out.arm = p.sub(cell.center).dot(cell.outward) + OPENING_OUTWARD;
        if (!Double.isFinite(out.rpm) || !Double.isFinite(out.hood) || out.rpm < MIN_RPM || out.rpm > MAX_RPM || out.hood < HOOD_MIN || out.hood > HOOD_MAX) {
            out.reason = "actuator limit";
            return out;
        }
        if (root.lead > MAX_LEAD) {
            out.reason = "lead limit";
            return out;
        }
        if (!HiveGeometry.passage(cell, p, root.velocity, radius)) {
            out.reason = "entry clearance/direction";
            return out;
        }
        out.impactProxy = HiveGeometry.impactProxy(cell, p, root.velocity, radius);
        out.valid = true;
        out.reason = "ok";
        return out;
    }

    /**
     * Solve lateral shooter offset exactly for stationary preview; no launcher profile required.
     */
    public static double geometricHeading(State s, Vec target) {
        return geometricHeading(s, target, SHOOTER, SHOOTER_YAW);
    }

    static double geometricHeading(State s, Vec target, Vec offset, double yaw) {
        Vec delta = target.sub(s.p);
        double bearing = Math.atan2(delta.y, delta.x);
        double side = -offset.x * Math.sin(yaw) + offset.y * Math.cos(yaw);
        if (delta.xy() <= Math.abs(side) + 1e-6) return Double.NaN;
        double heading = Vec.wrap(bearing - yaw - Math.asin(side / delta.xy()));
        Vec exit = s.p.add(new Vec(offset.x, offset.y, 0).yaw(heading));
        Vec forward = new Vec(Math.cos(heading + yaw), Math.sin(heading + yaw), 0);
        return target.sub(exit).dot(forward) > 0 ? heading : Double.NaN;
    }

    public static boolean ready(State state, Solution s, boolean sotm) {
        return s.valid && Math.abs(s.error) <= Math.atan2(LATERAL_TOL, Math.max(1, s.distance))
                && Math.abs(state.omega) <= MAX_OMEGA && state.v.xy() <= (sotm ? MAX_SPEED : MAX_STATIC_SPEED);
    }
}
