package org.firstinspires.ftc.teamcode.aimv3;

import java.util.List;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/**
 * Vision is optional. Only credible evidence of a cell transition revokes confirmation.
 */
public final class HiveTargetTracker {
    public final TargetKalman filter = new TargetKalman();
    private final boolean cameraVerified;
    private int sign = HiveGeometry.startingSign(), pending, count, seedCount;
    private long lastGood, lastFrame, pendingTime, targetTime;
    private boolean enabled, confirmed, transition;
    private long seedTime;
    private Vec pendingPoint, seedPoint, correction = new Vec(0, 0, 0);
    public String status = "manual cell unconfirmed";

    public HiveTargetTracker() {
        this(CAMERA_VERIFIED);
    }

    HiveTargetTracker(boolean cameraVerified) {
        this.cameraVerified = cameraVerified;
    }

    public void setEnabled(boolean value) {
        enabled = value;
        pending = count = 0;
        pendingTime = 0;
        seedPoint = null;
        seedTime = 0;
        seedCount = 0;
        // Preserve confirmation, transition evidence, and filter gate across toggles.
        status = value ? "vision enabled" : "odometry";
    }

    public boolean enabled() {
        return enabled;
    }

    public boolean transitioning() {
        return transition;
    }

    public void manualToggle() {
        sign = -sign;
        resetForCell();
        confirmManual();
    }

    public void confirmManual() {
        pending = count = 0;
        pendingTime = 0;
        transition = false;
        confirmed = true;
        status = "manual cell confirmed";
    }

    private void resetForCell() {
        filter.reset();
        lastGood = 0;
        seedPoint = null;
        seedTime = 0;
        seedCount = 0;
        correction = new Vec(0, 0, 0);
        targetTime = 0;
    }

    public int sign() {
        return sign;
    }

    public boolean confirmed(long now) {
        return confirmed && !transition;
    }

    public boolean visionFresh(long now) {
        return enabled && cameraVerified && RobotConfig.visionValid() && lastGood != 0 && now - lastGood <= VISION_HOLD * 1e9 && !transition;
    }

    public void ingest(List<VisionSource.Observation> list, PoseHistory history, long now) {
        if (!enabled || !cameraVerified || list == null || list.isEmpty()) return;
        // Invalid vision settings degrade to odometry targeting; they never revoke a confirmed cell.
        if (!RobotConfig.visionValid()) {
            status = "vision settings invalid; odometry";
            return;
        }
        long newest = 0;
        for (VisionSource.Observation o : list)
            if (o.captureNs <= now) newest = Math.max(newest, o.captureNs);
        if (newest <= lastFrame || now - newest > MAX_VISION_AGE * 1e9 || history.at(newest) == null)
            return;
        lastFrame = newest;
        int seen = 0;
        boolean ambiguous = false, currentDown = false;
        Vec sum = new Vec(0, 0, 0);
        double weights = 0, bestSigma = Double.POSITIVE_INFINITY;
        for (VisionSource.Observation o : list) {
            if (o.captureNs != newest || Math.abs(o.sign) != 1 || o.robotPoint == null || o.worldOffset == null
                    || !o.robotPoint.finite() || !o.worldOffset.finite() || !Double.isFinite(o.sigma)
                    || o.sigma <= 0 || o.sigma > VISION_MAX_SIGMA) continue;
            ShotSolver.State at = history.at(o.captureNs);
            if (at == null || Math.abs(at.omega) > VISION_MAX_OMEGA) continue;
            Vec world = at.p.add(o.robotPoint.yaw(at.h)).add(o.worldOffset);
            if (!world.finite()) continue;
            if (o.orientation == VisionSource.Orientation.UNKNOWN) continue;
            if (o.orientation == VisionSource.Orientation.DOWN) {
                // DOWN geometry differs from the UP model. Require a plausible point near the hive,
                // not the UP centroid, before considering this credible transition evidence.
                Vec nominal = HiveGeometry.nominal(o.sign).center;
                if (o.sign == sign && world.z > 0 && world.z < DOWN_Z_MAX && world.sub(nominal).xy() < VISION_MAX_OFFSET + 2 * OPENING_OUTWARD)
                    currentDown = true;
                continue;
            }
            if (world.z < VISION_Z_MIN || world.z > VISION_Z_MAX ||
                    world.sub(HiveGeometry.nominal(o.sign).center).norm() > VISION_MAX_OFFSET)
                continue;
            if (seen != 0 && seen != o.sign) {
                ambiguous = true;
                continue;
            }
            seen = o.sign;
            double w = 1 / (o.sigma * o.sigma);
            sum = sum.add(world.mul(w));
            weights += w;
            bestSigma = Math.min(bestSigma, o.sigma);
        }
        if (ambiguous || (seen == 0 && currentDown) || (seen == sign && currentDown)) {
            transition = true;
            pending = count = 0;
            status = "transition/ambiguous; confirm manually";
            return;
        }
        if (seen == 0 || weights == 0) return;
        Vec observed = sum.mul(1 / weights);
        // A confirmed same-cell observation never revokes manual confirmation or resets the filter.
        boolean confirmedByPair = false;
        if (seen == sign && confirmed && !transition) {
            pending = count = 0;
        } else {
            if (pending == seen && pendingPoint != null && newest - pendingTime <= CELL_CONFIRM_WINDOW * 1e9
                    && pendingPoint.sub(observed).norm() < CELL_CONSISTENCY) count++;
            else {
                pending = seen;
                count = 1;
            }
            pendingPoint = observed;
            pendingTime = newest;
            transition = true;
            status = "confirming cell";
            if (count < CELL_CONFIRM_FRAMES) return;
            if (seen != sign) {
                sign = seen;
                resetForCell();
            }
            // Same-cell recovery does not reset an established filter, even after many rejections.
            transition = false;
            confirmed = true;
            pending = count = 0;
            confirmedByPair = true;
        }
        // A manually confirmed cell can shoot from odometry immediately. Require two
        // agreeing frames to seed a previously empty vision filter, without revoking that confirmation.
        if (filter.estimate() == null && !confirmedByPair) {
            if (seedPoint == null || newest - seedTime > CELL_CONFIRM_WINDOW * 1e9 || seedPoint.sub(observed).norm() >= CELL_CONSISTENCY)
                seedCount = 1;
            else seedCount++;
            seedPoint = observed;
            seedTime = newest;
            if (seedCount < VISION_SEED_FRAMES) {
                status = "checking vision seed; odometry";
                return;
            }
        }
        seedPoint = null;
        seedTime = 0;
        seedCount = 0;
        if (filter.update(observed, bestSigma, newest)) {
            lastGood = newest;
            status = "vision locked";
        } else status = "vision outlier ignored";
    }

    /**
     * Smooth the position correction only within a cell. Never blend two different cells.
     */
    public HiveGeometry.Cell target(long now) {
        HiveGeometry.Cell nominal = HiveGeometry.nominal(sign);
        boolean fresh = visionFresh(now) && filter.estimate() != null;
        Vec desired = fresh ? filter.estimate().sub(nominal.center) : new Vec(0, 0, 0);
        if (!fresh && !transition && enabled && lastGood != 0 && now - lastGood > VISION_HOLD * 1e9)
            status = "vision stale; odometry";
        double dt = targetTime == 0 ? 0 : Math.max(0, Math.min(.1, (now - targetTime) * 1e-9));
        targetTime = now;
        Vec delta = desired.sub(correction);
        double n = delta.norm(), step = TARGET_SLEW * dt;
        if (n > step && n > 0) delta = delta.mul(step / n);
        correction = correction.add(delta);
        return new HiveGeometry.Cell(sign, nominal.center.add(correction));
    }

    public boolean settling(long now) {
        // No firing during a large correction transition. Vision loss alone does not revoke confirmation.
        Vec desired = visionFresh(now) && filter.estimate() != null ? filter.estimate().sub(HiveGeometry.nominal(sign).center) : new Vec(0, 0, 0);
        return desired.sub(correction).norm() > LATERAL_TOL;
    }
}
