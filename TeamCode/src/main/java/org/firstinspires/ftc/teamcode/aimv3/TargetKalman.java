package org.firstinspires.ftc.teamcode.aimv3;

/**
 * 3D random-walk Kalman filter of stationary opening in raw-odometry world frame.
 * Diagonal covariance, isotropic noise, chi-square gating. Never writes robot pose.
 */
public final class TargetKalman {
    private Vec stateVector;
    private double covarianceP;
    private long lastTimestampNs;
    public int acceptedObservationsCount, rejectedObservationsCount;

    public void reset() {
        stateVector = null;
        covarianceP = 0;
        lastTimestampNs = 0;
        acceptedObservationsCount = rejectedObservationsCount = 0;
    }

    public boolean update(Vec measurementVec, double measurementSigma, long timestampNs) {
        if (!measurementVec.finite() || !Double.isFinite(measurementSigma) || measurementSigma <= 0 || measurementSigma > RobotConfig.Tuning.VISION_MAX_SIGMA || timestampNs <= lastTimestampNs)
            return false;
        double measurementVarianceR = measurementSigma * measurementSigma;
        if (stateVector == null) {
            stateVector = measurementVec;
            covarianceP = measurementVarianceR;
            lastTimestampNs = timestampNs;
            acceptedObservationsCount++;
            return true;
        }
        covarianceP += RobotConfig.Tuning.KALMAN_Q * (timestampNs - lastTimestampNs) * 1e-9;
        lastTimestampNs = timestampNs;
        Vec innovation = measurementVec.sub(stateVector);
        double innovationCovarianceS = covarianceP + measurementVarianceR;
        if (innovation.dot(innovation) / innovationCovarianceS > RobotConfig.Tuning.KALMAN_GATE) {
            rejectedObservationsCount++;
            return false;
        }
        double kalmanGainK = covarianceP / innovationCovarianceS;
        stateVector = stateVector.add(innovation.mul(kalmanGainK));
        covarianceP = (1 - kalmanGainK) * covarianceP;
        acceptedObservationsCount++;
        return true;
    }

    public Vec estimate() {
        return stateVector;
    }

    public double sigma() {
        return stateVector == null ? Double.POSITIVE_INFINITY : Math.sqrt(covarianceP);
    }
}
