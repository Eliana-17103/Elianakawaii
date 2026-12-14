package org.firstinspires.ftc.teamcode.aimv3;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

public final class ShotSolver {
    public static final double G = 386.09;

    public static final class State {
        public final Vec p, v, a;
        public final double h, omega, alpha;

        public State(Vec position, double heading, Vec velocity, double angularVelocity) {
            this(position, heading, velocity, angularVelocity, new Vec(0, 0, 0), 0);
        }

        public State(Vec position, double heading, Vec velocity, double angularVelocity, Vec acceleration, double angularAcceleration) {
            this.p = position;
            this.h = heading;
            this.v = velocity;
            this.omega = angularVelocity;
            this.a = acceleration;
            this.alpha = angularAcceleration;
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
    private static double[] flight(Calibration calibration, double distance, double targetZ) {
        double flightTime = calibration.tof.get(distance), horizVel = distance / flightTime, vertVel = (calibration.referenceZ - calibration.releaseZ) / flightTime + .5 * G * flightTime;
        double discriminant = vertVel * vertVel - 2 * G * (targetZ - calibration.releaseZ);
        if (discriminant <= 0 || vertVel - G * flightTime >= 0)
            return null; // calibration itself must be on falling branch
        double actualFlightTime = (vertVel + Math.sqrt(discriminant)) / G;
        return new double[]{actualFlightTime, horizVel, vertVel};
    }

    private static final class Eval {
        double residual, heading, t, vh, vz, lead;
        Vec exit, velocity;
    }

    private static Eval evaluate(State state, Vec targetPoint, Calibration calibration, double distance, boolean sotm) {
        double[] flightParams = flight(calibration, distance, targetPoint.z);
        if (flightParams == null) return null;
        double flightTime = flightParams[0], headingAngle = Math.atan2(targetPoint.y - state.p.y, targetPoint.x - state.p.x) - SHOOTER_YAW;
        Vec originPoint = state.p.add(sotm ? state.v.mul(RELEASE_DELAY).add(state.a.mul(.5 * RELEASE_DELAY * RELEASE_DELAY)) : new Vec(0, 0, 0));
        Vec releaseVelocity = state.v.add(state.a.mul(RELEASE_DELAY));
        double releaseOmega = state.omega + state.alpha * RELEASE_DELAY;
        Vec exitPoint = null, inheritedVelocity = null, deltaVec = null;
        boolean done = false;
        // Jointly solve the rotated shooter offset, shooter velocity at release, and target bearing.
        for (int i = 0; i < HEADING_ITERS; i++) {
            Vec shooterOffset = new Vec(SHOOTER.x, SHOOTER.y, 0).yaw(headingAngle);
            exitPoint = originPoint.add(shooterOffset).add(new Vec(0, 0, calibration.releaseZ));
            inheritedVelocity = sotm ? releaseVelocity.add(new Vec(-releaseOmega * shooterOffset.y, releaseOmega * shooterOffset.x, 0)) : new Vec(0, 0, 0);
            deltaVec = targetPoint.sub(exitPoint).sub(inheritedVelocity.mul(flightTime));
            if (deltaVec.xy() < 1e-6) return null;
            double nextHeading = Vec.wrap(Math.atan2(deltaVec.y, deltaVec.x) - SHOOTER_YAW);
            if (Math.abs(Vec.wrap(nextHeading - headingAngle)) < 1e-7) {
                done = true;
                break;
            }
            headingAngle = nextHeading;
        }
        if (!done) return null;
        Eval eval = new Eval();
        eval.heading = headingAngle;
        eval.t = flightTime;
        eval.vh = flightParams[1];
        eval.vz = flightParams[2];
        eval.exit = exitPoint;
        eval.residual = deltaVec.xy() - flightParams[1] * flightTime;
        eval.lead = inheritedVelocity.xy() * flightTime;
        eval.velocity = new Vec(flightParams[1] * Math.cos(headingAngle + SHOOTER_YAW), flightParams[1] * Math.sin(headingAngle + SHOOTER_YAW), flightParams[2] - G * flightTime).add(inheritedVelocity);
        return eval;
    }

    /**
     * Full solve: with outward optimization latched, a complete grid pass (searchFull); otherwise the cell center.
     */
    public static Solution solve(State state, HiveGeometry.Cell cell, Calibration calibration, double radius, boolean sotm) {
        return outward() ? searchFull(state, cell, calibration, radius, sotm) : solve(state, cell, calibration, radius, sotm, null);
    }

    /**
     * One cheap solve: the cached outward point if it is still clear and valid, else the cell center.
     * The grid itself is only searched by searchSlice (spread over loops by ShotPipeline).
     */
    public static Solution solve(State state, HiveGeometry.Cell cell, Calibration calibration, double radius, boolean sotm, Vec cachedUV) {
        Solution preview = new Solution();
        Vec aimPoint = cell.point(depthAimOffset(state, cell, radius), 0); // = cell.center when straight on or AIM_DEPTH_IN = 0
        preview.entry = aimPoint;
        preview.heading = geometricHeading(state, aimPoint);
        preview.distance = aimPoint.sub(state.p.add(new Vec(SHOOTER.x, SHOOTER.y, 0).yaw(preview.heading))).xy();
        if (!state.finite()) {
            preview.reason = "invalid odometry";
            return preview;
        }
        if (calibration == null) {
            preview.reason = "no calibration profile";
            return preview;
        }
        if (Math.abs(calibration.releaseZ - SHOOTER.z) > .5) {
            preview.reason = "calibration exit height mismatch";
            return preview;
        }
        if (cachedUV != null && cachedUV.finite() && HiveGeometry.clearance(cachedUV.x, cachedUV.y) >= radius + MARGIN) {
            Solution cached = solvePoint(state, cell, cell.point(cachedUV.x, cachedUV.y), calibration, radius, sotm);
            if (cached.valid) return cached; // otherwise re-solve center immediately
        }
        if (HiveGeometry.clearance(0, 0) < radius + MARGIN) {
            preview.reason = "ball does not fit the opening";
            return preview;
        }
        Solution center = solvePoint(state, cell, aimPoint, calibration, radius, sotm);
        if (center.valid) return center;
        preview.reason = center.reason;
        return preview; // invalid: keep the geometric heading so the robot still turns sensibly
    }

    /**
     * Axis offset (inches, along the opening) where the horizontal line from the robot to the point AIM_DEPTH_IN behind
     * the opening center crosses the opening. Robot f inches in front of the opening and l inches to the side:
     * offset = l * k / (f + k), toward the robot's side (0 straight on). Clamped so the clearance AS SEEN FROM THE
     * SHOT ANGLE (side rims foreshortened by cos of the angle) stays >= radius + MARGIN. The old in-plane-only clamp let
     * corner shots sit ~0.3 in from the rim nearest the robot (2026-12-12); now steep shots slide back toward center.
     */
    static double depthAimOffset(State state, HiveGeometry.Cell cell, double radius) {
        double k = AIM_DEPTH_IN;
        if (!(k > 0) || !state.p.finite()) return 0;
        Vec rel = state.p.sub(cell.center);
        double front = rel.dot(cell.outward), side = rel.dot(cell.axis); // dot() of horizontal unit vectors: z ignored
        if (!(front > 1)) return 0; // beside/behind the opening plane: no sensible depth correction
        double offset = side * k / (front + k), need = radius + MARGIN;
        while (Math.abs(offset) > .05 && obliqueClearance(front, side, offset) < need) offset -= Math.signum(offset) * .1;
        return Math.abs(offset) <= .05 ? 0 : offset;
    }

    /** Clearance at axis offset `offset` for a shot from (front, side), measured perpendicular to the shot line. */
    static double obliqueClearance(double front, double side, double offset) {
        double lateral = side - offset, length = Math.hypot(front, lateral);
        return HiveGeometry.obliqueClearance(offset, 0, front / length, Math.abs(lateral) / length);
    }

    /**
     * A complete grid pass in one call (tests, Autonomous planning). Same result as running searchSlice to completion.
     */
    public static Solution searchFull(State state, HiveGeometry.Cell cell, Calibration calibration, double radius, boolean sotm) {
        Search pass = new Search();
        searchSlice(pass, state, cell, calibration, radius, sotm, Long.MAX_VALUE);
        return solve(state, cell, calibration, radius, sotm, pass.bestUV());
    }

    /**
     * Resumable outward-grid pass (incremental search). Grid points are visited in rings outward
     * from the center; ties go to the lower row-major index. Spread over several loops under a per-loop budget.
     */
    public static final class Search {
        int iterationIndex, bestIndex = -1, radiusCells = -1;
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
    public static boolean searchSlice(Search searchState, State state, HiveGeometry.Cell cell, Calibration calibration, double radius, boolean sotm, long budgetNs) {
        if (searchState.done) return true;
        if (!state.finite() || calibration == null || Math.abs(calibration.releaseZ - SHOOTER.z) > .5) {
            searchState.done = true;
            return true;
        }
        if (searchState.radiusCells < 0) searchState.radiusCells = GRID_RADIUS;
        int numCells = searchState.radiusCells, sideLength = 2 * numCells + 1;
        long startTimeNs = System.nanoTime(), deadlineNs = budgetNs > Long.MAX_VALUE - startTimeNs ? Long.MAX_VALUE : startTimeNs + budgetNs;
        boolean firstPoint = true;
        for (; searchState.iterationIndex < sideLength * sideLength; searchState.iterationIndex++) {
            if (!firstPoint && System.nanoTime() > deadlineNs) return false;
            int[] ringCoords = ringOrder(numCells, searchState.iterationIndex);
            int axisIndex = ringCoords[0], tangentIndex = ringCoords[1], index = (axisIndex + numCells) * sideLength + (tangentIndex + numCells);
            double axisOffset = axisIndex * GRID_STEP, tangentOffset = tangentIndex * GRID_STEP;
            if (HiveGeometry.clearance(axisOffset, tangentOffset) < radius + MARGIN) continue;
            firstPoint = false;
            Solution candidate = solvePoint(state, cell, cell.point(axisOffset, tangentOffset), calibration, radius, sotm);
            if (!candidate.valid) continue;
            double score = candidate.impactProxy - SCORE_A * Math.abs(axisOffset) / 1.5 - SCORE_B * Math.abs(tangentOffset) / 1.5;
            if (score > searchState.best || (score == searchState.best && searchState.bestIndex >= 0 && index < searchState.bestIndex)) {
                searchState.best = score;
                searchState.bestIndex = index;
                searchState.bestUV = new Vec(axisOffset, tangentOffset, 0);
            }
        }
        searchState.done = true;
        return true;
    }

    private static final java.util.Map<Integer, int[][]> RINGS = new java.util.HashMap<>();

    /**
     * k-th grid point ordered by ring (Chebyshev distance), then row-major.
     */
    static int[] ringOrder(int radiusCells, int index) {
        int[][] order = RINGS.get(radiusCells);
        if (order == null) {
            int sideLength = 2 * radiusCells + 1;
            Integer[] indices = new Integer[sideLength * sideLength];
            for (int i = 0; i < indices.length; i++) indices[i] = i;
            java.util.Arrays.sort(indices, (x, y) -> {
                int rx = Math.max(Math.abs(x / sideLength - radiusCells), Math.abs(x % sideLength - radiusCells)), ry = Math.max(Math.abs(y / sideLength - radiusCells), Math.abs(y % sideLength - radiusCells));
                return rx != ry ? Integer.compare(rx, ry) : Integer.compare(x, y);
            });
            order = new int[indices.length][];
            for (int i = 0; i < indices.length; i++)
                order[i] = new int[]{indices[i] / sideLength - radiusCells, indices[i] % sideLength - radiusCells};
            RINGS.put(radiusCells, order);
        }
        return order[index];
    }

    /**
     * No flight-time model (USE_TOF off): aim the launcher exit straight at the point and read RPM + hood from the table
     * at the horizontal exit-to-point distance. Stationary only; no entry-angle check (the table itself was measured scoring).
     */
    static Solution solveStationary(State state, HiveGeometry.Cell cell, Vec targetPoint, Calibration calibration, boolean sotm) {
        Solution solution = new Solution();
        solution.entry = targetPoint;
        solution.tof = solution.descent = Double.NaN;
        if (sotm) {
            solution.reason = "SOTM needs USE_TOF + a measured TOF column";
            return solution;
        }
        double heading = geometricHeading(state, targetPoint);
        if (!Double.isFinite(heading)) {
            solution.reason = "target too close";
            return solution;
        }
        Vec exit = state.p.add(new Vec(SHOOTER.x, SHOOTER.y, 0).yaw(heading));
        double distance = targetPoint.sub(exit).xy();
        solution.heading = heading;
        solution.distance = distance;
        solution.error = Vec.wrap(heading - (state.h + state.omega * RELEASE_DELAY + .5 * state.alpha * RELEASE_DELAY * RELEASE_DELAY));
        solution.arm = targetPoint.sub(cell.center).dot(cell.outward) + OPENING_OUTWARD;
        // Half an inch of slack at the ends (odometry noise at the first/last recorded spot); the table clamps, never extrapolates.
        if (distance < calibration.rpm.minDistance() - .5 || distance > calibration.rpm.maxDistance() + .5) {
            solution.reason = String.format(java.util.Locale.US, "outside calibrated range %.0f-%.0f in", calibration.rpm.minDistance(), calibration.rpm.maxDistance());
            return solution;
        }
        solution.rpm = calibration.rpm.get(distance);
        solution.hood = calibration.hood.get(distance);
        if (!Double.isFinite(solution.rpm) || !Double.isFinite(solution.hood) || solution.rpm < MIN_RPM || solution.rpm > MAX_RPM || solution.hood < HOOD_MIN || solution.hood > HOOD_MAX) {
            solution.reason = "actuator limit";
            return solution;
        }
        solution.valid = true;
        solution.reason = "ok (no TOF model)";
        return solution;
    }

    private static Solution solvePoint(State state, HiveGeometry.Cell cell, Vec targetPoint, Calibration calibration, double radius, boolean sotm) {
        if (calibration.tof == null) return solveStationary(state, cell, targetPoint, calibration, sotm);
        Solution solution = new Solution();
        solution.entry = targetPoint;
        solution.reason = "no calibrated root";
        double minDistance = calibration.tof.minDistance(), maxDistance = calibration.tof.maxDistance(), previousDistance = minDistance;
        Eval previousEval = null, rootEval = null;
        double distance = minDistance;
        // Scan for a bracket, then bisect. Never extrapolate or silently clamp lead.
        for (int i = 0; i <= ROOT_SCAN; i++) {
            double testDistance = minDistance + (maxDistance - minDistance) * i / ROOT_SCAN;
            Eval eval = evaluate(state, targetPoint, calibration, testDistance, sotm);
            if (eval == null) {
                previousEval = null;
                continue;
            }
            if (Math.abs(eval.residual) < ROOT_TOL) {
                rootEval = eval;
                distance = testDistance;
                break;
            }
            if (previousEval != null && Math.signum(previousEval.residual) != Math.signum(eval.residual)) {
                double lowDist = previousDistance, highDist = testDistance;
                Eval lowEval = previousEval;
                for (int k = 0; k < BISECT_ITERS; k++) {
                    distance = (lowDist + highDist) / 2;
                    rootEval = evaluate(state, targetPoint, calibration, distance, sotm);
                    if (rootEval == null) break;
                    if (Math.abs(rootEval.residual) < ROOT_TOL) break;
                    if (Math.signum(rootEval.residual) == Math.signum(lowEval.residual)) {
                        lowDist = distance;
                        lowEval = rootEval;
                    } else highDist = distance;
                }
                if (rootEval != null && Math.abs(rootEval.residual) < ROOT_ACCEPT_TOL) break;
                rootEval = null;
            }
            previousEval = eval;
            previousDistance = testDistance;
        }
        if (rootEval == null) return solution;
        solution.heading = rootEval.heading;
        solution.distance = distance;
        solution.tof = rootEval.t;
        solution.lead = rootEval.lead;
        solution.rpm = calibration.rpm.get(distance);
        solution.hood = calibration.hood.get(distance);
        solution.descent = Math.atan2(-rootEval.velocity.z, rootEval.velocity.xy());
        solution.error = Vec.wrap(solution.heading - (state.h + state.omega * RELEASE_DELAY + .5 * state.alpha * RELEASE_DELAY * RELEASE_DELAY));
        solution.arm = targetPoint.sub(cell.center).dot(cell.outward) + OPENING_OUTWARD;
        if (!Double.isFinite(solution.rpm) || !Double.isFinite(solution.hood) || solution.rpm < MIN_RPM || solution.rpm > MAX_RPM || solution.hood < HOOD_MIN || solution.hood > HOOD_MAX) {
            solution.reason = "actuator limit";
            return solution;
        }
        if (rootEval.lead > MAX_LEAD) {
            solution.reason = "lead limit";
            return solution;
        }
        if (!HiveGeometry.passage(cell, targetPoint, rootEval.velocity, radius)) {
            solution.reason = "entry clearance/direction";
            return solution;
        }
        solution.impactProxy = HiveGeometry.impactProxy(cell, targetPoint, rootEval.velocity, radius);
        solution.valid = true;
        solution.reason = "ok";
        return solution;
    }

    /**
     * Solve lateral shooter offset exactly for stationary preview; no launcher profile required.
     */
    public static double geometricHeading(State state, Vec targetPoint) {
        return geometricHeading(state, targetPoint, SHOOTER, SHOOTER_YAW);
    }

    static double geometricHeading(State state, Vec targetPoint, Vec shooterOffset, double yaw) {
        Vec deltaVec = targetPoint.sub(state.p);
        double bearingAngle = Math.atan2(deltaVec.y, deltaVec.x);
        double sideOffset = -shooterOffset.x * Math.sin(yaw) + shooterOffset.y * Math.cos(yaw);
        if (deltaVec.xy() <= Math.abs(sideOffset) + 1e-6) return Double.NaN;
        double headingAngle = Vec.wrap(bearingAngle - yaw - Math.asin(sideOffset / deltaVec.xy()));
        Vec exitPoint = state.p.add(new Vec(shooterOffset.x, shooterOffset.y, 0).yaw(headingAngle));
        Vec forwardVec = new Vec(Math.cos(headingAngle + yaw), Math.sin(headingAngle + yaw), 0);
        return targetPoint.sub(exitPoint).dot(forwardVec) > 0 ? headingAngle : Double.NaN;
    }

    public static boolean ready(State state, Solution solution, boolean sotm) {
        return solution.valid && Math.abs(solution.error) <= Math.atan2(LATERAL_TOL, Math.max(1, solution.distance))
                && Math.abs(state.omega) <= MAX_OMEGA && state.v.xy() <= (sotm ? MAX_SPEED : MAX_STATIC_SPEED);
    }
}
