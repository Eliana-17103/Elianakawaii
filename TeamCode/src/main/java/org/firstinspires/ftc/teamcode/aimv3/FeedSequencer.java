package org.firstinspires.ftc.teamcode.aimv3;

/**
 * Hardware-independent timed pulse state machine. Counts completed pulses, not physical balls.
 * Optional loop-aware ending: if the next loop would overshoot the pulse end by more than ending now
 * undershoots it, the pulse ends now. Records achieved on/off/volley times for tuning.
 */
public final class FeedSequencer {
    private long until, recoverUntil, pulseRecovery, pulseStart, lastEnd, volleyStart;
    private int completed;
    private boolean held, feeding;
    private double lastOnSeconds = Double.NaN, lastOffSeconds = Double.NaN, volleySeconds = Double.NaN;

    public boolean feeding() {
        return feeding;
    }

    public int completed() {
        return completed;
    }

    public boolean recovering(long nowNs) {
        return nowNs < recoverUntil;
    }

    /**
     * True when the next pulse would be the first of a volley.
     */
    public boolean firstOfVolley() {
        return completed == 0 && !feeding;
    }

    public double lastOnS() {
        return lastOnSeconds;
    }

    public double lastOffS() {
        return lastOffSeconds;
    }

    /**
     * First pulse start to last completed pulse end of the most recent volley (NaN until one pulse completes).
     */
    public double volleyS() {
        return volleySeconds;
    }

    public void cancel(long nowNs) {
        if (feeding) {
            recoverUntil = Math.max(recoverUntil, nowNs + pulseRecovery);
            lastEnd = nowNs;
        }
        feeding = false;
        until = 0;
        held = false;
        completed = 0;
    }

    /**
     * Original API: no loop-aware ending.
     */
    public boolean step(long nowNs, boolean request, boolean safe, boolean startReady, int pulseLimit, double pulseSeconds, double recoverySeconds) {
        return step(nowNs, request, safe, startReady, pulseLimit, pulseSeconds, recoverySeconds, 0);
    }

    /**
     * @param loopSeconds estimated loop period in seconds; 0 disables loop-aware ending.
     */
    public boolean step(long nowNs, boolean request, boolean safe, boolean startReady, int pulseLimit, double pulseSeconds, double offSeconds, double loopSeconds) {
        if (!request || !safe) {
            cancel(nowNs);
            return false;
        }
        if (!held) {
            held = true;
            completed = 0;
        }
        if (feeding) {
            long remainingNs = until - nowNs;
            boolean endEarly = loopSeconds > 0 && remainingNs > 0 && remainingNs < (long) (loopSeconds * .5e9);
            if (remainingNs > 0 && !endEarly)
                return true; // aim/vision flicker never truncates an initiated pulse
            feeding = false;
            completed++;
            recoverUntil = nowNs + pulseRecovery;
            lastOnSeconds = (nowNs - pulseStart) * 1e-9;
            lastEnd = nowNs;
            volleySeconds = (nowNs - volleyStart) * 1e-9;
        }
        if (startReady && nowNs >= recoverUntil && completed < pulseLimit) {
            if (completed == 0) volleyStart = nowNs;
            else lastOffSeconds = (nowNs - lastEnd) * 1e-9;
            feeding = true;
            pulseStart = nowNs;
            until = nowNs + (long) (pulseSeconds * 1e9);
            pulseRecovery = (long) (offSeconds * 1e9);
        }
        return feeding;
    }
}
