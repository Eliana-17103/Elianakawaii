package org.firstinspires.ftc.teamcode.biobuzz;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.aimv3.HeadingLock;
import org.firstinspires.ftc.teamcode.aimv3.Vec;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.HEADING_STRENGTH;
import static org.firstinspires.ftc.teamcode.biobuzz.TeleOpConfig.Tuning.*;

/**
 * Turns aimv3's target heading into a rotation input for FieldCentricMecanum.
 * Uses HeadingLock: your tuned Pedro foresight heading PID with braking prediction.
 * A wrong-direction check stops aiming if the robot rotates away from the target (wrong AIM_TURN_SIGN
 * or a Pedro heading sign problem) instead of letting it spin.
 */
public final class AimAssist {
    private final Follower follower;
    private final ForesightConfig config;
    private final TurnSignMonitor monitor = new TurnSignMonitor();
    private final CoarseTurn coarse = new CoarseTurn();
    private double lastTurn, lastError = Double.NaN;

    public AimAssist(Follower follower, ForesightConfig config) {
        this.follower = follower;
        this.config = config;
    }

    public void reset(long now) {
        monitor.reset(now);
        coarse.reset();
        lastTurn = 0;
        lastError = Double.NaN;
    }

    public double lastTurn() {
        return lastTurn;
    }

    public double lastErrorRad() {
        return lastError;
    }

    /**
     * Non-null once the robot was seen turning away from the target; aim should stop.
     */
    public String fault() {
        return monitor.fault;
    }

    /**
     * True once the robot has reached the target this aim session (turn sign confirmed).
     */
    public boolean signProven() {
        return monitor.proven();
    }

    /**
     * Rotation input for FieldCentricMecanum.drive(...).
     */
    public double rotation(double targetHeading, long now) {
        double heading = follower.pose().heading(), omega = follower.velocity().omega;
        double turn, error = Vec.wrap(targetHeading - heading);
        Double coarseTurn = coarse.update(error, omega);
        turn = coarseTurn != null ? coarseTurn // large error: committed direction, no +/-180 deg chatter
                : HeadingLock.turn(follower, config, targetHeading, HEADING_STRENGTH);
        lastTurn = turn;
        lastError = error;
        monitor.update(lastError, omega, turn, now);
        return monitor.fault != null ? 0 : AIM_TURN_SIGN * turn;
    }

    /**
     * True while the large-error (committed direction) turn is active.
     */
    public boolean coarse() {
        return coarse.active();
    }

    /**
     * Large-error turn (Pedro convention). Near 180 deg the error's sign flips with sensor noise, and a normal
     * controller then reverses every loop and the robot buzzes in place. Above AIM_COARSE_DEG this picks a direction
     * once (the spin already under way if the target is nearly behind, else the shorter way) and keeps it,
     * at AIM_COARSE_POWER, until the error is below AIM_COARSE_DEG. Pure and testable.
     */
    public static final class CoarseTurn {
        private int dir;

        public void reset() {
            dir = 0;
        }

        public boolean active() {
            return dir != 0;
        }

        /**
         * @return fixed turn power while the error is large, or null to use the heading controller.
         */
        public Double update(double error, double omega) {
            if (!Double.isFinite(error) || Math.abs(error) < Math.toRadians(AIM_COARSE_DEG)) {
                dir = 0;
                return null;
            }
            if (dir == 0) {
                dir = Math.abs(error) > Math.toRadians(160) && Math.abs(omega) > .3 ? (int) Math.signum(omega) : (error >= 0 ? 1 : -1);
                if (dir == 0) dir = 1;
            }
            return dir * AIM_COARSE_POWER;
        }
    }

    /**
     * Pure, testable wrong-direction detector (Pedro convention: + turn should give + omega).
     * Only active until the robot first reaches the target (|error| < AIM_SIGN_PROVEN_DEG): a wrong sign can never
     * get there, so after that the sign is proven and pushes or hits can no longer be mistaken for a wrong sign.
     */
    public static final class TurnSignMonitor {
        String fault;
        private long enabledAt, last;
        private double wrongS, lastAbsErr = Double.NaN;
        private boolean proven;

        public void reset(long now) {
            fault = null;
            enabledAt = now;
            last = 0;
            wrongS = 0;
            lastAbsErr = Double.NaN;
            proven = false;
        }

        public String fault() {
            return fault;
        }

        public boolean proven() {
            return proven;
        }

        public void update(double error, double omega, double turn, long now) {
            if (fault != null || proven) return;
            if (Math.abs(error) < Math.toRadians(AIM_SIGN_PROVEN_DEG)) {
                proven = true;
                return;
            }
            double dt = last == 0 ? 0 : Math.min(.1, (now - last) * 1e-9);
            last = now;
            double absErr = Math.abs(error);
            boolean away = (now - enabledAt) * 1e-9 > AIM_FAULT_GRACE_S && Math.abs(turn) > AIM_FAULT_MIN_TURN
                    && omega * turn < 0 && Math.abs(omega) > AIM_FAULT_MIN_OMEGA && Double.isFinite(lastAbsErr) && absErr > lastAbsErr;
            wrongS = away ? wrongS + dt : Math.max(0, wrongS - dt);
            lastAbsErr = absErr;
            if (wrongS > AIM_FAULT_S)
                fault = "robot turned away from target: flip TeleOpConfig.AIM_TURN_SIGN";
        }
    }
}
