package org.firstinspires.ftc.teamcode.balltrackingv1;

import static org.firstinspires.ftc.teamcode.balltrackingv1.TrackingConstants.*;

/**
 * Lenient "did we get the ball?" logic. Pure (feed it amps and time), unit-tested.
 * <p>
 * A ball counts when EITHER the intake current rises CURRENT_SPIKE_AMPS above its running baseline for
 * CURRENT_SPIKE_S, OR (fallback, because our sensors are noisy) the intake mouth has been at the ball for
 * POSSESSION_FALLBACK_S. The current path only ever makes a confirm faster; it can never block one.
 */
public final class PossessionDetector {
    public enum Reason {NONE, CURRENT, TIMER}

    private double baseline = Double.NaN, spikeS, sinceOnS, atBallS;
    private boolean atBall;
    private Reason reason = Reason.NONE;
    private double lastAmps = Double.NaN;

    /** Call when the intake turns on for a new ball. */
    public void reset() {
        baseline = Double.NaN;
        spikeS = 0;
        sinceOnS = 0;
        atBallS = 0;
        atBall = false;
        reason = Reason.NONE;
        lastAmps = Double.NaN;
    }

    /** Call once the intake mouth has reached the ball (starts the fallback timer). */
    public void atBall() {
        atBall = true;
    }

    /**
     * @param amps intake motor current, or NaN if not read / USE_CURRENT is off
     * @param dtS  loop time, seconds
     * @return true once possession is decided (stays true until reset)
     */
    public boolean update(double amps, double dtS) {
        if (reason != Reason.NONE) return true;
        double dt = Double.isFinite(dtS) ? Math.max(0, Math.min(dtS, .1)) : 0;
        sinceOnS += dt;
        if (atBall) atBallS += dt;
        lastAmps = amps;
        if (USE_CURRENT && Double.isFinite(amps) && sinceOnS >= CURRENT_IGNORE_S) {
            if (!Double.isFinite(baseline)) baseline = amps;
            boolean high = amps - baseline >= CURRENT_SPIKE_AMPS;
            spikeS = high ? spikeS + dt : 0;
            // Only learn the baseline while not spiking, so a long grab doesn't erase itself.
            if (!high && CURRENT_BASELINE_TAU_S > 0) baseline += (amps - baseline) * Math.min(1, dt / CURRENT_BASELINE_TAU_S);
            if (spikeS >= CURRENT_SPIKE_S) reason = Reason.CURRENT;
        }
        if (reason == Reason.NONE && atBall && atBallS >= POSSESSION_FALLBACK_S) reason = Reason.TIMER;
        return reason != Reason.NONE;
    }

    public Reason reason() {
        return reason;
    }

    public double baseline() {
        return baseline;
    }

    public double lastAmps() {
        return lastAmps;
    }
}
