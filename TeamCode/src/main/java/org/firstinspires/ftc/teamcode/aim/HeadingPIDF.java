package org.firstinspires.ftc.teamcode.aim;

/**
 * Heading PIDF with: angle wrapping, static feedforward (faded near zero error), deadband with hysteresis,
 * derivative on MEASUREMENT (no kick when the target moves), low-passed rates, anti-windup, output slew limit.
 * Positive output = counter-clockwise (matches Pedro's positive heading).
 */
public final class HeadingPIDF {
    // ---- Gains (starting points) ----
    public double kP = 1.1;      // power per rad
    public double kI = 0.0;      // leave 0 until kP/kD/kF are good
    public double kD = 0.08;     // power per (rad/s) on measured rate
    public double kF = 0.07;     // static feedforward: power to just start rotating
    public double kV = 0.0;      // target-rate feedforward (helps while translating)

    // ---- Anti-jitter ----
    public double deadbandRad     = Math.toRadians(1.0);  // enter lock
    public double deadbandExitRad = Math.toRadians(2.0);  // leave lock (hysteresis)
    public double kFRampRad       = Math.toRadians(6.0);  // kF fades to 0 across this error
    public double iZoneRad        = Math.toRadians(15.0);
    public double iMaxPower       = 0.15;
    public double maxOutput       = 0.8;
    public double maxSlewPerSec   = 12.0;                 // output slew limit
    public double rateAlpha       = 0.35;                 // rate low-pass (lower = smoother)

    private boolean locked, hasLast;
    private double integral, lastMeas, lastTarget, omega, targetRate, lastOut;

    public static double wrap(double a) {
        a = (a + Math.PI) % (2.0 * Math.PI);
        if (a < 0) a += 2.0 * Math.PI;
        return a - Math.PI;
    }

    public void reset() {
        locked = hasLast = false;
        integral = lastMeas = lastTarget = omega = targetRate = lastOut = 0.0;
    }

    public boolean isLocked() { return locked; }

    public double calculate(double target, double measured, double dt) {
        double err = wrap(target - measured);
        double a = Math.abs(err);

        if (hasLast) {
            omega      += rateAlpha * (wrap(measured - lastMeas) / dt - omega);
            targetRate += rateAlpha * (wrap(target - lastTarget) / dt - targetRate);
        }
        lastMeas = measured; lastTarget = target; hasLast = true;

        if (locked) { if (a > deadbandExitRad) locked = false; }
        else if (a < deadbandRad) locked = true;

        double out;
        if (locked) {
            integral = 0.0;
            out = 0.0;
        } else {
            if (kI > 0 && a < iZoneRad) {
                integral += err * dt;
                double lim = iMaxPower / kI;
                integral = Math.max(-lim, Math.min(lim, integral));
            } else {
                integral = 0.0;
            }
            double ff = kF * Math.signum(err) * Math.min(1.0, a / kFRampRad);
            out = kP * err + kI * integral - kD * omega + ff + kV * targetRate;
            out = Math.max(-maxOutput, Math.min(maxOutput, out));
        }

        double step = maxSlewPerSec * dt;
        out = lastOut + Math.max(-step, Math.min(step, out - lastOut));
        lastOut = out;
        return out;
    }
}
