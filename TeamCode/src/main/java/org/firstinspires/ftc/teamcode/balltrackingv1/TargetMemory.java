package org.firstinspires.ftc.teamcode.balltrackingv1;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import static org.firstinspires.ftc.teamcode.balltrackingv1.TrackingConstants.*;

/**
 * Field memory of balls, in Pedro field coordinates. Pure (no hardware) and unit-tested.
 * <ul>
 *   <li>New sightings near a remembered ball refine it (so bumped balls are followed).</li>
 *   <li>Sightings far from everything become new candidates; MIN_HITS sightings make them trusted.</li>
 *   <li>A ball the camera SHOULD see but doesn't, for MISS_REMOVE_S, is forgotten.</li>
 * </ul>
 */
public final class TargetMemory {

    public static final class Target {
        public final int id;
        public double x, y;
        public int hits, attempts;
        double missS;
        boolean seenThisFrame;

        Target(int id, double x, double y) {
            this.id = id;
            this.x = x;
            this.y = y;
            this.hits = 1;
        }

        public boolean trusted() {
            return hits >= MIN_HITS;
        }

        public double distanceTo(double px, double py) {
            return Math.hypot(x - px, y - py);
        }
    }

    /** Answers "should the camera see a ball at (x, y) right now?" */
    public interface Visibility {
        boolean shouldSee(double x, double y);
    }

    private final List<Target> targets = new ArrayList<>();
    private int nextId = 1;

    public List<Target> targets() {
        return Collections.unmodifiableList(targets);
    }

    public boolean contains(Target t) {
        return t != null && targets.contains(t);
    }

    public void remove(Target t) {
        targets.remove(t);
    }

    public void clear() {
        targets.clear();
    }

    /**
     * Feed ONE fresh camera frame (call only when a new frame arrived, even if it has zero detections).
     *
     * @param points     projected field points {x, y, ...} seen in this frame
     * @param visibility what the camera should see now; null = skip miss accounting (e.g. pose unknown)
     * @param frameDtS   time since the previous fresh frame, seconds
     */
    public void update(List<double[]> points, Visibility visibility, double frameDtS) {
        for (Target t : targets) t.seenThisFrame = false;
        for (double[] p : points) {
            if (p == null || p.length < 2 || !Double.isFinite(p[0]) || !Double.isFinite(p[1])) continue;
            Target best = null;
            double bestD = ASSOCIATION_GATE_IN;
            for (Target t : targets) {
                if (t.seenThisFrame) continue;
                double d = t.distanceTo(p[0], p[1]);
                if (d <= bestD) {
                    bestD = d;
                    best = t;
                }
            }
            if (best == null) {
                Target t = new Target(nextId++, p[0], p[1]);
                t.seenThisFrame = true;
                targets.add(t);
            } else {
                double a = Math.max(0, Math.min(1, MEMORY_BLEND));
                best.x += a * (p[0] - best.x);
                best.y += a * (p[1] - best.y);
                best.hits++;
                best.missS = 0;
                best.seenThisFrame = true;
            }
        }
        if (visibility == null) return;
        double dt = Double.isFinite(frameDtS) ? Math.max(0, Math.min(frameDtS, .2)) : 0;
        for (int i = targets.size() - 1; i >= 0; i--) {
            Target t = targets.get(i);
            if (t.seenThisFrame) continue;
            if (visibility.shouldSee(t.x, t.y)) {
                t.missS += dt;
                if (t.missS >= MISS_REMOVE_S) targets.remove(i);
            } else {
                t.missS = 0; // out of view: keep it, we just can't check it
            }
        }
    }

    /** Trusted, not-given-up targets, closest first by the given cost. */
    public interface Cost {
        /** @return cost to collect t, or NaN/infinite to skip it */
        double of(Target t);
    }

    public Target best(Cost cost) {
        Target best = null;
        double bestCost = Double.POSITIVE_INFINITY;
        for (Target t : targets) {
            if (!t.trusted() || t.attempts >= MAX_ATTEMPTS) continue;
            double c = cost.of(t);
            if (Double.isFinite(c) && c < bestCost) {
                bestCost = c;
                best = t;
            }
        }
        return best;
    }
}
