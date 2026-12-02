package org.firstinspires.ftc.teamcode.aimv3;

import java.util.Arrays;
import java.util.Comparator;

/**
 * 1-D lookup: distance (in) -> value (hood deg, flywheel RPM, ...). Build one table per output.
 * <p>
 * Modes:
 * PCHIP  (default) monotone cubic. Passes through every point, never overshoots between them, smooth slope.
 * Best when your calibration points are good.
 * LINEAR           Passes through every point, kinks at each. Most predictable, least smooth.
 * POLY             Least-squares polynomial (degree 1..3). Does NOT pass through points; smooths measurement noise.
 * Best when points are noisy or you only trust the overall trend.
 * <p>
 * Queries outside [minDistance, maxDistance] are CLAMPED (never extrapolated): a bad extrapolation
 * means a missed shot or an over-revved flywheel.
 */
public final class LaunchTable {
    public enum Mode {LINEAR, PCHIP, POLY}

    private final double[] distances, values, slopes;
    private Mode mode = Mode.PCHIP;
    private double[] coef = new double[0];
    private final double xMid;
    private final double xScale;

    public LaunchTable(double[] distances, double[] values) {
        if (distances.length != values.length)
            throw new IllegalArgumentException("length mismatch");
        if (distances.length < 2) throw new IllegalArgumentException("need at least 2 points");
        for (int i = 0; i < distances.length; i++)
            if (!Double.isFinite(distances[i]) || !Double.isFinite(values[i]))
                throw new IllegalArgumentException("nonfinite calibration");

        Integer[] indices = new Integer[distances.length];
        for (int i = 0; i < indices.length; i++) indices[i] = i;
        Arrays.sort(indices, Comparator.comparingDouble(i -> distances[i]));
        this.distances = new double[indices.length];
        this.values = new double[indices.length];
        for (int i = 0; i < indices.length; i++) {
            this.distances[i] = distances[indices[i]];
            this.values[i] = values[indices[i]];
        }
        for (int i = 1; i < this.distances.length; i++)
            if (!(this.distances[i] > this.distances[i - 1]))
                throw new IllegalArgumentException("duplicate distance: " + this.distances[i]);
        slopes = pchipSlopes(this.distances, this.values);
        xMid = 0.5 * (this.distances[0] + this.distances[this.distances.length - 1]);
        xScale = 0.5 * (this.distances[this.distances.length - 1] - this.distances[0]);
        fitPoly(2);
    }

    public LaunchTable useLinear() {
        mode = Mode.LINEAR;
        return this;
    }

    public LaunchTable usePchip() {
        mode = Mode.PCHIP;
        return this;
    }

    public LaunchTable usePoly(int degree) {
        fitPoly(degree);
        mode = Mode.POLY;
        return this;
    }

    public Mode mode() {
        return mode;
    }

    public double minDistance() {
        return distances[0];
    }

    public double maxDistance() {
        return distances[distances.length - 1];
    }

    public boolean inRange(double distance) {
        return distance >= distances[0] && distance <= distances[distances.length - 1];
    }

    public double get(double distance) {
        if (!Double.isFinite(distance)) throw new IllegalArgumentException("nonfinite distance");
        distance = Math.max(distances[0], Math.min(distances[distances.length - 1], distance));
        int segIndex = segment(distance);
        switch (mode) {
            case LINEAR: {
                double frac = (distance - distances[segIndex]) / (distances[segIndex + 1] - distances[segIndex]);
                return values[segIndex] + frac * (values[segIndex + 1] - values[segIndex]);
            }
            case POLY: {
                double normalizedX = (distance - xMid) / xScale, evalResult = 0;
                for (int k = coef.length - 1; k >= 0; k--) evalResult = evalResult * normalizedX + coef[k];
                return evalResult;
            }
            default: { // PCHIP (cubic Hermite)
                double step = distances[segIndex + 1] - distances[segIndex], frac = (distance - distances[segIndex]) / step;
                double frac2 = frac * frac, frac3 = frac2 * frac;
                return (2 * frac3 - 3 * frac2 + 1) * values[segIndex] + (frac3 - 2 * frac2 + frac) * step * slopes[segIndex]
                        + (-2 * frac3 + 3 * frac2) * values[segIndex + 1] + (frac3 - frac2) * step * slopes[segIndex + 1];
            }
        }
    }

    /**
     * RMS error of the current mode at the calibration points (0 for LINEAR/PCHIP; trend-fit error for POLY).
     */
    public double rmsError() {
        double sumSqErr = 0;
        for (int i = 0; i < distances.length; i++) {
            double err = get(distances[i]) - values[i];
            sumSqErr += err * err;
        }
        return Math.sqrt(sumSqErr / distances.length);
    }

    // ---------------- internals ----------------
    private int segment(double distance) {
        int index = 0;
        while (index < distances.length - 2 && distance > distances[index + 1]) index++;
        return index;
    }

    private static double[] pchipSlopes(double[] distances, double[] values) {
        int numPoints = distances.length;
        double[] stepIntervals = new double[numPoints - 1], secantSlopes = new double[numPoints - 1], slopes = new double[numPoints];
        for (int k = 0; k < numPoints - 1; k++) {
            stepIntervals[k] = distances[k + 1] - distances[k];
            secantSlopes[k] = (values[k + 1] - values[k]) / stepIntervals[k];
        }
        if (numPoints == 2) {
            slopes[0] = slopes[1] = secantSlopes[0];
            return slopes;
        }
        for (int k = 1; k < numPoints - 1; k++) {
            if (secantSlopes[k - 1] * secantSlopes[k] <= 0) slopes[k] = 0;          // local extremum or flat: no overshoot
            else {
                double weight1 = 2 * stepIntervals[k] + stepIntervals[k - 1], weight2 = stepIntervals[k] + 2 * stepIntervals[k - 1];
                slopes[k] = (weight1 + weight2) / (weight1 / secantSlopes[k - 1] + weight2 / secantSlopes[k]);
            }
        }
        slopes[0] = endSlope(stepIntervals[0], stepIntervals[1], secantSlopes[0], secantSlopes[1]);
        slopes[numPoints - 1] = endSlope(stepIntervals[numPoints - 2], stepIntervals[numPoints - 3], secantSlopes[numPoints - 2], secantSlopes[numPoints - 3]);
        return slopes;
    }

    private static double endSlope(double h0, double h1, double secantSlope0, double secantSlope1) {
        double slopeVal = ((2 * h0 + h1) * secantSlope0 - h0 * secantSlope1) / (h0 + h1);
        if (Math.signum(slopeVal) != Math.signum(secantSlope0)) return 0;
        if (Math.signum(secantSlope0) != Math.signum(secantSlope1) && Math.abs(slopeVal) > 3 * Math.abs(secantSlope0)) return 3 * secantSlope0;
        return slopeVal;
    }

    /**
     * Least squares via normal equations on x scaled to [-1,1] (well-conditioned for degree <= 3).
     */
    private void fitPoly(int degree) {
        int numTerms = Math.max(1, Math.min(3, Math.min(degree, distances.length - 1))) + 1;
        double[][] augmentedMatrix = new double[numTerms][numTerms + 1];
        for (int i = 0; i < distances.length; i++) {
            double normalizedX = (distances[i] - xMid) / xScale;
            double[] powers = new double[2 * numTerms - 1];
            powers[0] = 1;
            for (int k = 1; k < powers.length; k++) powers[k] = powers[k - 1] * normalizedX;
            for (int row = 0; row < numTerms; row++) {
                for (int col = 0; col < numTerms; col++) augmentedMatrix[row][col] += powers[row + col];
                augmentedMatrix[row][numTerms] += values[i] * powers[row];
            }
        }
        for (int col = 0; col < numTerms; col++) {                         // Gaussian elimination, partial pivoting
            int pivotRow = col;
            for (int row = col + 1; row < numTerms; row++) if (Math.abs(augmentedMatrix[row][col]) > Math.abs(augmentedMatrix[pivotRow][col])) pivotRow = row;
            double[] tempRow = augmentedMatrix[col];
            augmentedMatrix[col] = augmentedMatrix[pivotRow];
            augmentedMatrix[pivotRow] = tempRow;
            for (int row = col + 1; row < numTerms; row++) {
                double factor = augmentedMatrix[row][col] / augmentedMatrix[col][col];
                for (int k = col; k <= numTerms; k++) augmentedMatrix[row][k] -= factor * augmentedMatrix[col][k];
            }
        }
        double[] solution = new double[numTerms];
        for (int row = numTerms - 1; row >= 0; row--) {
            double sum = augmentedMatrix[row][numTerms];
            for (int col = row + 1; col < numTerms; col++) sum -= augmentedMatrix[row][col] * solution[col];
            solution[row] = sum / augmentedMatrix[row][row];
        }
        coef = solution;
    }
}
