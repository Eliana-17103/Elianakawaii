package org.firstinspires.ftc.teamcode.aimv3;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.*;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/**
 * Optional filtered native Pedro velocity and bounded acceleration; raw pose stays untouched.
 */
public final class RobotMotion {
    private ShotSolver.State previousState;
    private Vec velocityVec = new Vec(0, 0, 0), accelerationVec = velocityVec;
    private double angularVelocity, angularAcceleration;
    private long lastTimestampNs;

    public void reset() {
        previousState = null;
        lastTimestampNs = 0;
        velocityVec = accelerationVec = new Vec(0, 0, 0);
        angularVelocity = angularAcceleration = 0;
    }

    /**
     * Extrapolate the most recent sampled pose only to this loop's computation time.
     */
    public static ShotSolver.State predict(ShotSolver.State state, double deltaTimeSec) {
        return new ShotSolver.State(state.p.add(state.v.mul(deltaTimeSec)).add(state.a.mul(.5 * deltaTimeSec * deltaTimeSec)),
                Vec.wrap(state.h + state.omega * deltaTimeSec + .5 * state.alpha * deltaTimeSec * deltaTimeSec), state.v.add(state.a.mul(deltaTimeSec)), state.omega + state.alpha * deltaTimeSec, state.a, state.alpha);
    }

    public ShotSolver.State update(ShotSolver.State raw, long nowNs) {
        if (!raw.finite()) {
            reset();
            return raw;
        }
        double deltaTimeSec = (nowNs - lastTimestampNs) * 1e-9;
        if (previousState == null || deltaTimeSec <= 0 || deltaTimeSec > MOTION_MAX_DT) {
            velocityVec = raw.v;
            angularVelocity = raw.omega;
            accelerationVec = new Vec(0, 0, 0);
            angularAcceleration = 0;
        } else {
            double gain = VELOCITY_FILTER_TAU == 0 ? 1 : 1 - Math.exp(-deltaTimeSec / VELOCITY_FILTER_TAU);
            // Reduce filter lag for real changes in motion.
            if (raw.v.sub(velocityVec).xy() > VELOCITY_JUMP) gain = Math.max(gain, VELOCITY_JUMP_GAIN);
            Vec nextVelocity = velocityVec.add(raw.v.sub(velocityVec).mul(gain));
            double nextAngularVelocity = angularVelocity + gain * (raw.omega - angularVelocity);
            Vec measuredAccel = nextVelocity.sub(velocityVec).mul(1 / deltaTimeSec);
            double magnitude = measuredAccel.xy();
            if (magnitude > MAX_ACCEL && magnitude > 0) measuredAccel = measuredAccel.mul(MAX_ACCEL / magnitude);
            double accelGain = 1 - Math.exp(-deltaTimeSec / ACCEL_FILTER_TAU);
            accelerationVec = accelerationVec.add(measuredAccel.sub(accelerationVec).mul(accelGain));
            angularAcceleration += accelGain * (Vec.clamp((nextAngularVelocity - angularVelocity) / deltaTimeSec, -MAX_ALPHA, MAX_ALPHA) - angularAcceleration);
            velocityVec = nextVelocity;
            angularVelocity = nextAngularVelocity;
        }
        previousState = raw;
        lastTimestampNs = nowNs;
        Vec outVelocity = velocityVec.xy() < VELOCITY_DEADBAND && raw.v.xy() < VELOCITY_DEADBAND ? new Vec(0, 0, 0) : velocityVec;
        double outOmega = Math.abs(angularVelocity) < OMEGA_DEADBAND && Math.abs(raw.omega) < OMEGA_DEADBAND ? 0 : angularVelocity;
        return new ShotSolver.State(raw.p, raw.h, outVelocity, outOmega, USE_ACCELERATION ? accelerationVec : new Vec(0, 0, 0), USE_ACCELERATION ? angularAcceleration : 0);
    }
}
