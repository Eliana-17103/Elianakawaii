package org.firstinspires.ftc.teamcode.aimv3;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/**
 * Optional filtered native Pedro velocity and bounded acceleration; raw pose stays untouched.
 */
public final class RobotMotion {
    private ShotSolver.State previous;
    private Vec v = new Vec(0, 0, 0), a = v;
    private double omega, alpha;
    private long last;

    public void reset() {
        previous = null;
        last = 0;
        v = a = new Vec(0, 0, 0);
        omega = alpha = 0;
    }

    /**
     * Extrapolate the most recent sampled pose only to this loop's computation time.
     */
    public static ShotSolver.State predict(ShotSolver.State s, double dt) {
        return new ShotSolver.State(s.p.add(s.v.mul(dt)).add(s.a.mul(.5 * dt * dt)),
                Vec.wrap(s.h + s.omega * dt + .5 * s.alpha * dt * dt), s.v.add(s.a.mul(dt)), s.omega + s.alpha * dt, s.a, s.alpha);
    }

    public ShotSolver.State update(ShotSolver.State raw, long now) {
        if (!raw.finite()) {
            reset();
            return raw;
        }
        double dt = (now - last) * 1e-9;
        if (previous == null || dt <= 0 || dt > MOTION_MAX_DT) {
            v = raw.v;
            omega = raw.omega;
            a = new Vec(0, 0, 0);
            alpha = 0;
        } else {
            double gain = VELOCITY_FILTER_TAU == 0 ? 1 : 1 - Math.exp(-dt / VELOCITY_FILTER_TAU);
            // Reduce filter lag for real changes in motion.
            if (raw.v.sub(v).xy() > VELOCITY_JUMP) gain = Math.max(gain, VELOCITY_JUMP_GAIN);
            Vec next = v.add(raw.v.sub(v).mul(gain));
            double nextOmega = omega + gain * (raw.omega - omega);
            Vec measuredA = next.sub(v).mul(1 / dt);
            double mag = measuredA.xy();
            if (mag > MAX_ACCEL && mag > 0) measuredA = measuredA.mul(MAX_ACCEL / mag);
            double ag = 1 - Math.exp(-dt / ACCEL_FILTER_TAU);
            a = a.add(measuredA.sub(a).mul(ag));
            alpha += ag * (Vec.clamp((nextOmega - omega) / dt, -MAX_ALPHA, MAX_ALPHA) - alpha);
            v = next;
            omega = nextOmega;
        }
        previous = raw;
        last = now;
        Vec outV = v.xy() < VELOCITY_DEADBAND && raw.v.xy() < VELOCITY_DEADBAND ? new Vec(0, 0, 0) : v;
        double outW = Math.abs(omega) < OMEGA_DEADBAND && Math.abs(raw.omega) < OMEGA_DEADBAND ? 0 : omega;
        return new ShotSolver.State(raw.p, raw.h, outV, outW, USE_ACCELERATION ? a : new Vec(0, 0, 0), USE_ACCELERATION ? alpha : 0);
    }
}
