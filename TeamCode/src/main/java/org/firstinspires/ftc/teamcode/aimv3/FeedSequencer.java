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
    private double lastOnS = Double.NaN, lastOffS = Double.NaN, volleyS = Double.NaN;

    public boolean feeding() {
        return feeding;
    }

    public int completed() {
        return completed;
    }

    public boolean recovering(long now) {
        return now < recoverUntil;
    }

    /**
     * True when the next pulse would be the first of a volley.
     */
    public boolean firstOfVolley() {
        return completed == 0 && !feeding;
    }

    public double lastOnS() {
        return lastOnS;
    }

    public double lastOffS() {
        return lastOffS;
    }

    /**
     * First pulse start to last completed pulse end of the most recent volley (NaN until one pulse completes).
     */
    public double volleyS() {
        return volleyS;
    }

    public void cancel(long now) {
        if (feeding) {
            recoverUntil = Math.max(recoverUntil, now + pulseRecovery);
            lastEnd = now;
        }
        feeding = false;
        until = 0;
        held = false;
        completed = 0;
    }

    /**
     * Original API: no loop-aware ending.
     */
    public boolean step(long now, boolean request, boolean safe, boolean startReady, int limit, double pulse, double recovery) {
        return step(now, request, safe, startReady, limit, pulse, recovery, 0);
    }

    /**
     * @param loopS estimated loop period in seconds; 0 disables loop-aware ending.
     */
    public boolean step(long now, boolean request, boolean safe, boolean startReady, int limit, double pulse, double off, double loopS) {
        if (!request || !safe) {
            cancel(now);
            return false;
        }
        if (!held) {
            held = true;
            completed = 0;
        }
        if (feeding) {
            long remaining = until - now;
            boolean endEarly = loopS > 0 && remaining > 0 && remaining < (long) (loopS * .5e9);
            if (remaining > 0 && !endEarly)
                return true; // aim/vision flicker never truncates an initiated pulse
            feeding = false;
            completed++;
            recoverUntil = now + pulseRecovery;
            lastOnS = (now - pulseStart) * 1e-9;
            lastEnd = now;
            volleyS = (now - volleyStart) * 1e-9;
        }
        if (startReady && now >= recoverUntil && completed < limit) {
            if (completed == 0) volleyStart = now;
            else lastOffS = (now - lastEnd) * 1e-9;
            feeding = true;
            pulseStart = now;
            until = now + (long) (pulse * 1e9);
            pulseRecovery = (long) (off * 1e9);
        }
        return feeding;
    }
}
