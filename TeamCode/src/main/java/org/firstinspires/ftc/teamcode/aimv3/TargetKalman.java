package org.firstinspires.ftc.teamcode.aimv3;

/**
 * 2D random-walk Kalman filter of the stationary opening's x/y in the raw-odometry world frame.
 * Odometry drifts only in x/y, so only x/y is estimated; the opening height is fixed CAD geometry (OPENING_Z),
 * and the camera's z is used only for gating and the z check in HiveTargetTracker.
 * Isotropic in x/y (covariance P*I, one scalar), chi-square gating with 2 degrees of freedom. Never writes robot pose.
 */
public final class TargetKalman {
    private double stateX, stateY;
    private boolean initialized;
    private double covarianceP;
    private long lastTimestampNs;
    public int acceptedObservationsCount, rejectedObservationsCount;

    public void reset() {
        initialized = false;
        stateX = stateY = 0;
        covarianceP = 0;
        lastTimestampNs = 0;
        acceptedObservationsCount = rejectedObservationsCount = 0;
    }

    /**
     * @param measurementVec world point from vision; only x and y are used
     * @return true if accepted, false if invalid or rejected by the gate
     */
    public boolean update(Vec measurementVec, double measurementSigma, long timestampNs) {
        if (!Double.isFinite(measurementVec.x) || !Double.isFinite(measurementVec.y) || !Double.isFinite(measurementSigma)
                || measurementSigma <= 0 || measurementSigma > RobotConfig.Tuning.VISION_MAX_SIGMA || timestampNs <= lastTimestampNs)
            return false;
        double measurementVarianceR = measurementSigma * measurementSigma;
        if (!initialized) {
            stateX = measurementVec.x;
            stateY = measurementVec.y;
            covarianceP = measurementVarianceR;
            lastTimestampNs = timestampNs;
            initialized = true;
            acceptedObservationsCount++;
            return true;
        }
        // Predict: random walk (odometry drift makes the fixed opening appear to move in x/y).
        covarianceP += RobotConfig.Tuning.KALMAN_Q * (timestampNs - lastTimestampNs) * 1e-9;
        lastTimestampNs = timestampNs;
        double innovationX = measurementVec.x - stateX, innovationY = measurementVec.y - stateY;
        double innovationCovarianceS = covarianceP + measurementVarianceR;
        // Mahalanobis distance^2 ~ chi-square(2): KALMAN_GATE = 13.82 is the 99.9% point.
        if ((innovationX * innovationX + innovationY * innovationY) / innovationCovarianceS > RobotConfig.Tuning.KALMAN_GATE) {
            rejectedObservationsCount++;
            return false;
        }
        double kalmanGainK = covarianceP / innovationCovarianceS;
        stateX += kalmanGainK * innovationX;
        stateY += kalmanGainK * innovationY;
        covarianceP = (1 - kalmanGainK) * covarianceP;
        acceptedObservationsCount++;
        return true;
    }

    /** True once the filter has been seeded. */
    public boolean hasEstimate() {
        return initialized;
    }

    /**
     * x/y correction from a nominal opening center (z = 0: the height is never corrected), or null before seeding.
     */
    public Vec correctionFrom(Vec nominalCenter) {
        return initialized ? new Vec(stateX - nominalCenter.x, stateY - nominalCenter.y, 0) : null;
    }

    /** One-axis standard deviation of the x/y estimate (inches). */
    public double sigma() {
        return initialized ? Math.sqrt(covarianceP) : Double.POSITIVE_INFINITY;
    }
}
