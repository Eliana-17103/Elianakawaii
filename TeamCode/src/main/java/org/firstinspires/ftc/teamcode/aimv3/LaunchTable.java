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

    private final double[] x, y, slope;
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
        Integer[] idx = new Integer[distances.length];
        for (int i = 0; i < idx.length; i++) idx[i] = i;
        Arrays.sort(idx, Comparator.comparingDouble(i -> distances[i]));
        x = new double[idx.length];
        y = new double[idx.length];
        for (int i = 0; i < idx.length; i++) {
            x[i] = distances[idx[i]];
            y[i] = values[idx[i]];
        }
        for (int i = 1; i < x.length; i++)
            if (!(x[i] > x[i - 1]))
                throw new IllegalArgumentException("duplicate distance: " + x[i]);
        slope = pchipSlopes(x, y);
        xMid = 0.5 * (x[0] + x[x.length - 1]);
        xScale = 0.5 * (x[x.length - 1] - x[0]);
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
        return x[0];
    }

    public double maxDistance() {
        return x[x.length - 1];
    }

    public boolean inRange(double d) {
        return d >= x[0] && d <= x[x.length - 1];
    }

    public double get(double d) {
        if (!Double.isFinite(d)) throw new IllegalArgumentException("nonfinite distance");
        d = Math.max(x[0], Math.min(x[x.length - 1], d));
        int i = segment(d);
        switch (mode) {
            case LINEAR: {
                double t = (d - x[i]) / (x[i + 1] - x[i]);
                return y[i] + t * (y[i + 1] - y[i]);
            }
            case POLY: {
                double u = (d - xMid) / xScale, r = 0;
                for (int k = coef.length - 1; k >= 0; k--) r = r * u + coef[k];
                return r;
            }
            default: { // PCHIP (cubic Hermite)
                double h = x[i + 1] - x[i], t = (d - x[i]) / h;
                double t2 = t * t, t3 = t2 * t;
                return (2 * t3 - 3 * t2 + 1) * y[i] + (t3 - 2 * t2 + t) * h * slope[i]
                        + (-2 * t3 + 3 * t2) * y[i + 1] + (t3 - t2) * h * slope[i + 1];
            }
        }
    }

    /**
     * RMS error of the current mode at the calibration points (0 for LINEAR/PCHIP; trend-fit error for POLY).
     */
    public double rmsError() {
        double s = 0;
        for (int i = 0; i < x.length; i++) {
            double e = get(x[i]) - y[i];
            s += e * e;
        }
        return Math.sqrt(s / x.length);
    }

    // ---------------- internals ----------------
    private int segment(double d) {
        int i = 0;
        while (i < x.length - 2 && d > x[i + 1]) i++;
        return i;
    }

    private static double[] pchipSlopes(double[] x, double[] y) {
        int n = x.length;
        double[] h = new double[n - 1], del = new double[n - 1], m = new double[n];
        for (int k = 0; k < n - 1; k++) {
            h[k] = x[k + 1] - x[k];
            del[k] = (y[k + 1] - y[k]) / h[k];
        }
        if (n == 2) {
            m[0] = m[1] = del[0];
            return m;
        }
        for (int k = 1; k < n - 1; k++) {
            if (del[k - 1] * del[k] <= 0) m[k] = 0;          // local extremum or flat: no overshoot
            else {
                double w1 = 2 * h[k] + h[k - 1], w2 = h[k] + 2 * h[k - 1];
                m[k] = (w1 + w2) / (w1 / del[k - 1] + w2 / del[k]);
            }
        }
        m[0] = endSlope(h[0], h[1], del[0], del[1]);
        m[n - 1] = endSlope(h[n - 2], h[n - 3], del[n - 2], del[n - 3]);
        return m;
    }

    private static double endSlope(double h0, double h1, double d0, double d1) {
        double m = ((2 * h0 + h1) * d0 - h0 * d1) / (h0 + h1);
        if (Math.signum(m) != Math.signum(d0)) return 0;
        if (Math.signum(d0) != Math.signum(d1) && Math.abs(m) > 3 * Math.abs(d0)) return 3 * d0;
        return m;
    }

    /**
     * Least squares via normal equations on x scaled to [-1,1] (well-conditioned for degree <= 3).
     */
    private void fitPoly(int degree) {
        int p = Math.max(1, Math.min(3, Math.min(degree, x.length - 1))) + 1;
        double[][] A = new double[p][p + 1];
        for (int i = 0; i < x.length; i++) {
            double u = (x[i] - xMid) / xScale;
            double[] pw = new double[2 * p - 1];
            pw[0] = 1;
            for (int k = 1; k < pw.length; k++) pw[k] = pw[k - 1] * u;
            for (int r = 0; r < p; r++) {
                for (int c = 0; c < p; c++) A[r][c] += pw[r + c];
                A[r][p] += y[i] * pw[r];
            }
        }
        for (int c = 0; c < p; c++) {                         // Gaussian elimination, partial pivoting
            int piv = c;
            for (int r = c + 1; r < p; r++) if (Math.abs(A[r][c]) > Math.abs(A[piv][c])) piv = r;
            double[] tmp = A[c];
            A[c] = A[piv];
            A[piv] = tmp;
            for (int r = c + 1; r < p; r++) {
                double f = A[r][c] / A[c][c];
                for (int k = c; k <= p; k++) A[r][k] -= f * A[c][k];
            }
        }
        double[] sol = new double[p];
        for (int r = p - 1; r >= 0; r--) {
            double s = A[r][p];
            for (int c = r + 1; c < p; c++) s -= A[r][c] * sol[c];
            sol[r] = s / A[r][r];
        }
        coef = sol;
    }
}
