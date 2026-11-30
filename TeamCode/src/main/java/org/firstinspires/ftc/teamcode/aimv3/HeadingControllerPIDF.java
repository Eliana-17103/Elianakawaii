package org.firstinspires.ftc.teamcode.aimv3;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/** One heading controller, with optional Pedro braking coefficients. Angles in radians. */
public final class HeadingControllerPIDF {
    private double integral, output, lastTarget, rate;
    private long lastTime;
    public void reset() {
        integral = output = lastTarget = rate = 0;
        lastTime = 0;
    }
    public double update(double target, double heading, double omega, double b1, double b2, long now) {
        if (!Double.isFinite(target) || !Double.isFinite(heading) || !Double.isFinite(omega)) {
            reset();
            return 0;
        }
        double dt = lastTime == 0 ? .02 : Math.max(.001, Math.min(.1, (now - lastTime) * 1e-9));
        if (lastTime != 0) rate += (1 - Math.exp(-dt / HEAD_RATE_TAU)) * (Vec.wrap(target - lastTarget) / dt - rate);
        lastTime = now;
        lastTarget = target;
        double error = Vec.wrap(target - heading);
        double e = HEAD_PREDICTIVE_BRAKE ? Vec.wrap(error - b1 * omega - b2 * omega * Math.abs(omega)) : error;
        if (!Double.isFinite(e)) {
            reset();
            return 0;
        }
        double deadband = Math.toRadians(HEAD_DEADBAND_DEG);
        double f = HEAD_KF * Math.signum(e) * Math.min(1, Math.abs(e) / Math.toRadians(HEAD_F_RAMP_DEG));
        double candidate = HEAD_KI > 0 ? Vec.clamp(integral + HEAD_KI * e * dt, -HEAD_I_LIMIT, HEAD_I_LIMIT) : 0;
        double base = HEAD_KP * e - HEAD_KD * omega + f + HEAD_KV * rate;
        if (Math.abs(base + candidate) <= HEAD_MAX_POWER || Math.signum(e) != Math.signum(base + candidate)) integral = candidate;
        double desired = base + integral;
        if (Math.abs(error) < deadband && Math.abs(omega) < HEAD_SETTLE_RATE && Math.abs(rate) < HEAD_SETTLE_RATE) {
            desired = 0;
            integral = 0;
        }
        desired = Vec.clamp(desired, -HEAD_MAX_POWER, HEAD_MAX_POWER);
        output += Vec.clamp(desired - output, -HEAD_SLEW * dt, HEAD_SLEW * dt);
        return output;
    }
}