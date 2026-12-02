package org.firstinspires.ftc.teamcode.aimv3;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/**
 * Per-ball, per-fire-mode feeder timing and RPM gating. Read fresh each loop so live edits apply between pulses.
 */
public final class FeedProfile {
    public final RobotConfig.FireMode mode;
    /**
     * pulseS: feeder on-time. offS: minimum feeder-off time before the next pulse.
     */
    public final double pulseS, offS, readyS, rpmTol, followRpmDrop;
    /**
     * RAPID keeps RPM/hood setpoints latched for the whole volley, not only during a pulse.
     */
    public final boolean latchVolley;

    public FeedProfile(RobotConfig.FireMode mode, double pulseS, double offS, double readyS, double rpmTol, double followRpmDrop, boolean latchVolley) {
        this.mode = mode;
        this.pulseS = pulseS;
        this.offS = offS;
        this.readyS = readyS;
        this.rpmTol = rpmTol;
        this.followRpmDrop = followRpmDrop;
        this.latchVolley = latchVolley;
    }

    public static FeedProfile of(Calibration.Ball ball, RobotConfig.FireMode mode) {
        boolean nectar = ball == Calibration.Ball.NECTAR;
        double tol = nectar ? NECTAR_RPM_TOL : RPM_TOL, ready = nectar ? NECTAR_READY_S : READY_S;
        if (mode == RobotConfig.FireMode.RAPID)
            return new FeedProfile(mode, nectar ? NECTAR_RAPID_PULSE_S : RAPID_PULSE_S, Math.max(MIN_OFF_S, nectar ? NECTAR_RAPID_OFF_S : RAPID_OFF_S),
                    ready, tol, nectar ? NECTAR_RAPID_RPM_DROP : RAPID_RPM_DROP, true);
        return new FeedProfile(RobotConfig.FireMode.PRECISION, nectar ? NECTAR_FEED_PULSE_S : FEED_PULSE_S,
                Math.max(MIN_OFF_S, nectar ? NECTAR_RECOVERY_S : RECOVERY_S), ready, tol, 0, false);
    }

    /**
     * Lower bound on volley time excluding spin-up (first pulse readiness not included).
     */
    public double minVolleyS(int n) {
        return n <= 0 ? 0 : n * pulseS + (n - 1) * offS;
    }
}
