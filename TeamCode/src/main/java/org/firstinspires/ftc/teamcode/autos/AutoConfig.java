package org.firstinspires.ftc.teamcode.autos;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Autonomous knobs, live-editable in Panels (read every loop).
 */
@Configurable
public final class AutoConfig {
    private AutoConfig() {
    }

    /**
     * Balls fired in the opening volley. Timed-pulse mode (RobotConfig.Tuning.CONTINUOUS_FEED = false) stops after
     * this many pulses; continuous mode uses SHOOT_FEED_S instead (the robot cannot count balls).
     */
    public static int SHOT_COUNT = 4;

    /**
     * Continuous feed (the default, same as TeleOp): seconds the transfer actually runs (time spent feeding, not wall
     * time) before the volley counts as done. Must be long enough to clear all SHOT_COUNT balls. Not measured yet.
     */
    public static double SHOOT_FEED_S = 3;

    /**
     * Give up on shooting after this many seconds from START (aim never settled, RPM never ready, ...) and run the
     * path anyway, so the robot still leaves the start.
     */
    public static double SHOOT_TIMEOUT_S = 8;
}
