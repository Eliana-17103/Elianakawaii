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
    private Vec pendingObservedPoint, seedObservedPoint, correction = new Vec(0, 0, 0);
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
        seedObservedPoint = null;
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
        seedObservedPoint = null;
        seedTime = 0;
        seedCount = 0;
        correction = new Vec(0, 0, 0);
        targetTime = 0;
    }

    public int sign() {
        return sign;
    }

    public boolean confirmed(long nowNs) {
        return confirmed && !transition;
    }

    public boolean visionFresh(long nowNs) {
        return enabled && cameraVerified && RobotConfig.visionValid() && lastGood != 0 && nowNs - lastGood <= VISION_HOLD * 1e9 && !transition;
    }

    public void ingest(List<VisionSource.Observation> list, PoseHistory history, long nowNs) {
        if (!enabled || !cameraVerified || list == null || list.isEmpty()) return;
        // Invalid vision settings degrade to odometry targeting; they never revoke a confirmed cell.
        if (!RobotConfig.visionValid()) {
            status = "vision settings invalid; odometry";
            return;
        }
        long newestTimestamp = 0;
        for (VisionSource.Observation observation : list)
            if (observation.captureNs <= nowNs) newestTimestamp = Math.max(newestTimestamp, observation.captureNs);
        if (newestTimestamp <= lastFrame || nowNs - newestTimestamp > MAX_VISION_AGE * 1e9 || history.at(newestTimestamp) == null)
            return;
        lastFrame = newestTimestamp;
        int seenSign = 0;
        boolean ambiguous = false, currentDown = false;
        Vec sum = new Vec(0, 0, 0);
        double totalWeight = 0, bestSigma = Double.POSITIVE_INFINITY;
        for (VisionSource.Observation observation : list) {
            if (observation.captureNs != newestTimestamp || Math.abs(observation.sign) != 1 || observation.robotPoint == null || observation.worldOffset == null
                    || !observation.robotPoint.finite() || !observation.worldOffset.finite() || !Double.isFinite(observation.sigma)
                    || observation.sigma <= 0 || observation.sigma > VISION_MAX_SIGMA) continue;
            ShotSolver.State stateAtCapture = history.at(observation.captureNs);
            if (stateAtCapture == null || Math.abs(stateAtCapture.omega) > VISION_MAX_OMEGA) continue;
            Vec worldPoint = stateAtCapture.p.add(observation.robotPoint.yaw(stateAtCapture.h)).add(observation.worldOffset);
            if (!worldPoint.finite()) continue;
            if (observation.orientation == VisionSource.Orientation.UNKNOWN) continue;
            if (observation.orientation == VisionSource.Orientation.DOWN) {
                // DOWN geometry differs from the UP model. Require a plausible point near the hive,
                // not the UP centroid, before considering this credible transition evidence.
                Vec nominalCenter = HiveGeometry.nominal(observation.sign).center;
                if (observation.sign == sign && worldPoint.z > 0 && worldPoint.z < DOWN_Z_MAX && worldPoint.sub(nominalCenter).xy() < VISION_MAX_OFFSET + 2 * OPENING_OUTWARD)
                    currentDown = true;
                continue;
            }
            if (worldPoint.z < VISION_Z_MIN || worldPoint.z > VISION_Z_MAX ||
                    worldPoint.sub(HiveGeometry.nominal(observation.sign).center).norm() > VISION_MAX_OFFSET)
                continue;
            if (seenSign != 0 && seenSign != observation.sign) {
                ambiguous = true;
                continue;
            }
            seenSign = observation.sign;
            double weight = 1 / (observation.sigma * observation.sigma);
            sum = sum.add(worldPoint.mul(weight));
            totalWeight += weight;
            bestSigma = Math.min(bestSigma, observation.sigma);
        }
        if (ambiguous || (seenSign == 0 && currentDown) || (seenSign == sign && currentDown)) {
            transition = true;
            pending = count = 0;
            status = "transition/ambiguous; confirm manually";
            return;
        }
        if (seenSign == 0 || totalWeight == 0) return;
        Vec observedPoint = sum.mul(1 / totalWeight);
        // A confirmed same-cell observation never revokes manual confirmation or resets the filter.
        boolean confirmedByPair = false;
        if (seenSign == sign && confirmed && !transition) {
            pending = count = 0;
        } else {
            if (pending == seenSign && pendingObservedPoint != null && newestTimestamp - pendingTime <= CELL_CONFIRM_WINDOW * 1e9
                    && pendingObservedPoint.sub(observedPoint).norm() < CELL_CONSISTENCY) count++;
            else {
                pending = seenSign;
                count = 1;
            }
            pendingObservedPoint = observedPoint;
            pendingTime = newestTimestamp;
            transition = true;
            status = "confirming cell";
            if (count < CELL_CONFIRM_FRAMES) return;
            if (seenSign != sign) {
                sign = seenSign;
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
            if (seedObservedPoint == null || newestTimestamp - seedTime > CELL_CONFIRM_WINDOW * 1e9 || seedObservedPoint.sub(observedPoint).norm() >= CELL_CONSISTENCY)
                seedCount = 1;
            else seedCount++;
            seedObservedPoint = observedPoint;
            seedTime = newestTimestamp;
            if (seedCount < VISION_SEED_FRAMES) {
                status = "checking vision seed; odometry";
                return;
            }
        }
        seedObservedPoint = null;
        seedTime = 0;
        seedCount = 0;
        if (filter.update(observedPoint, bestSigma, newestTimestamp)) {
            lastGood = newestTimestamp;
            status = "vision locked";
        } else status = "vision outlier ignored";
    }

    /**
     * Smooth the position correction only within a cell. Never blend two different cells.
     */
    public HiveGeometry.Cell target(long nowNs) {
        HiveGeometry.Cell nominalCell = HiveGeometry.nominal(sign);
        boolean fresh = visionFresh(nowNs) && filter.estimate() != null;
        Vec desiredCorrection = fresh ? filter.estimate().sub(nominalCell.center) : new Vec(0, 0, 0);
        if (!fresh && !transition && enabled && lastGood != 0 && nowNs - lastGood > VISION_HOLD * 1e9)
            status = "vision stale; odometry";
        double deltaTimeSec = targetTime == 0 ? 0 : Math.max(0, Math.min(.1, (nowNs - targetTime) * 1e-9));
        targetTime = nowNs;
        Vec deltaCorrection = desiredCorrection.sub(correction);
        double normDelta = deltaCorrection.norm(), maxStep = TARGET_SLEW * deltaTimeSec;
        if (normDelta > maxStep && normDelta > 0) deltaCorrection = deltaCorrection.mul(maxStep / normDelta);
        correction = correction.add(deltaCorrection);
        return new HiveGeometry.Cell(sign, nominalCell.center.add(correction));
    }

    public boolean settling(long nowNs) {
        // No firing during a large correction transition. Vision loss alone does not revoke confirmation.
        Vec desiredCorrection = visionFresh(nowNs) && filter.estimate() != null ? filter.estimate().sub(HiveGeometry.nominal(sign).center) : new Vec(0, 0, 0);
        return desiredCorrection.sub(correction).norm() > LATERAL_TOL;
    }
}
