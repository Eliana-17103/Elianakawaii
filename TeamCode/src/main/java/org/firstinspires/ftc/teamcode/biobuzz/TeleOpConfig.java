package org.firstinspires.ftc.teamcode.biobuzz;

import com.bylazar.configurables.annotations.Configurable;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/**
 * Settings for BioBuzzTeleOp that are not part of aimv3 (drive, intake, flower, defense, manual launcher, aim assist).
 * Launcher hardware, shot solving and auto-shot settings stay in aimv3.RobotConfig.
 */
public final class TeleOpConfig {
    private TeleOpConfig() {
    }

    // ===== BUILD-ONLY hardware names (from the FieldC TeleOp) =====
    public static final String LEFT_FRONT = "left_front_drive", LEFT_BACK = "left_back_drive",
            RIGHT_FRONT = "right_front_drive", RIGHT_BACK = "right_back_drive";
    public static final String INTAKE = "intake", LEFT_INTAKE_SERVO = "left_intake_servo", RIGHT_INTAKE_SERVO = "right_intake_servo";
    public static final String FLOWER = "flower_intake", DEFENSE = "defense", IMU_NAME = "imu";
    // Control Hub REMOUNTED 2026-12-11. In the robot frame used everywhere else (FRONT = launcher exit = intake side,
    // same as Pedro's front, see Constants): REV logo faces BACKWARD (away from the intake), USB port faces UP.
    // Earlier mountings: logo RIGHT, USB FORWARD (earlier 2026-12-11); logo FORWARD, USB LEFT (2026-12-10).
    // If the hub is moved again, update both values.
    // Only FieldCentricMecanum reads this (hub-IMU fallback when DRIVE_HEADING_PINPOINT is false or Pinpoint heading is NaN);
    // Pedro and aim use the Pinpoint's own IMU.
    public static final RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD;
    public static final RevHubOrientationOnRobot.UsbFacingDirection IMU_USB = RevHubOrientationOnRobot.UsbFacingDirection.UP;

    /**
     * The alliance's Auto start pose {x, y, headingRad}. Red = blue rotated 180 deg about the field center.
     */
    public static double[] allianceStart(boolean red) {
        double x = Tuning.BLUE_START_X, y = Tuning.BLUE_START_Y, h = Math.toRadians(Tuning.BLUE_START_HEADING_DEG), c = Tuning.FIELD_CENTER;
        return red ? new double[]{2 * c - x, 2 * c - y, org.firstinspires.ftc.teamcode.aimv3.Vec.wrap(h + Math.PI)} : new double[]{x, y, h};
    }

    /**
     * Pedro heading (radians) that points away from this alliance's drivers. Red = blue rotated 180 deg.
     */
    public static double awayHeading(boolean red) {
        double h = Math.toRadians(Tuning.BLUE_AWAY_HEADING_DEG);
        return org.firstinspires.ftc.teamcode.aimv3.Vec.wrap(red ? h + Math.PI : h);
    }

    // ===== Panels surface: ONLY these mutable fields are live-editable (fullpanels / configurables 1.0+) =====
    @Configurable
    public static final class Tuning {
        private Tuning() {
        }

        // ---- drive (FieldC values) ----
        public static double DEADZONE = .05, NORMAL_SPEED = 1.0, SLOW_SPEED = .35, STRAFE_BOOST = 1.1;
        /**
         * Angle from the robot FRONT (Pedro front = launcher exit = intake side) to the drive math's "forward" (the FieldC
         * motor frame). 0: FieldC's motor-forward IS the launcher side (also what the original Pedro drivetrain config implies).
         * Set 2026-12-10 after the Options test: launcher pointed away + Options with Math.PI drove completely backwards.
         * Hardware fact: do not use it to fix "which way is away" (that is BLUE_AWAY_HEADING_DEG / Options).
         * Math.PI flips forward/back and left/right together; rotation is unaffected.
         */
        public static double DRIVE_HEADING_OFFSET = 0;
        /**
         * BioBuzzTeleOp field-centric: the Pedro heading at which the robot FRONT (launcher exit / intake side) points straight
         * away from the BLUE drivers. Red = this + 180 (the field is rotationally symmetric). Default = the blue Auto start
         * heading, which reproduces the START-reset behaviour measured on 2026-12-10. If stick-up drives toward you on both
         * alliances, add 180.
         */
        public static double BLUE_AWAY_HEADING_DEG = -90;
        /**
         * true = field-centric uses the Pinpoint (Pedro) heading, which aim already relies on; false = the Control Hub IMU
         * (needs IMU_LOGO / IMU_USB to match the hub mounting exactly). Falls back to the hub IMU if Pinpoint heading is unavailable.
         */
        public static boolean DRIVE_HEADING_PINPOINT = true;

        // ---- manual launcher, flywheel motor RPM (FieldC was 1320 / 0 / 2500 / 10 ticks/s at 28 ticks/rev) ----
        public static double MANUAL_START_RPM = 2830, MANUAL_MIN_RPM = 0, MANUAL_MAX_RPM = 5360, MANUAL_STEP_RPM = 20;
        /**
         * Intake motor power applied whenever the transfer is feeding, so the intake pushes balls along with it.
         * Negative = in (measured 2026-12-04). The driver's triggers win if they ask for more inward.
         */
        public static double TRANSFER_INTAKE_POWER = -.5;
        /**
         * G1 RT outtake: transfer power (0..1) run BACKWARD (opposite of shooting) while RT is past OUTTAKE_TRIGGER.
         * The intake runs out at the trigger value at the same time.
         */
        public static double OUTTAKE_TRANSFER_POWER = 1, OUTTAKE_TRIGGER = .1;

        // ---- aim assist ----
        /**
         * Converts Pedro's turn power (+ = counter-clockwise) into this drive's rotation input.
         * +1 measured on the robot (2026-11-30); -1 was the untested default.
         * If aiming turns the robot AWAY from the target, the fault check disables aim and tells you: flip this.
         */
        public static double AIM_TURN_SIGN = 1;
        /**
         * Wrong-direction check: commanded turn above this, spinning away faster than this, for this long.
         */
        public static double AIM_FAULT_MIN_TURN = .12, AIM_FAULT_MIN_OMEGA = .4, AIM_FAULT_S = .25, AIM_FAULT_GRACE_S = .3;
        /**
         * Once the robot gets this close to the target, the turn sign is proven and the check switches off (pushes are fine).
         */
        public static double AIM_SIGN_PROVEN_DEG = 3;
        /**
         * Above this error, turn at a fixed power in one committed direction (prevents chatter when the target is behind).
         */
        public static double AIM_COARSE_DEG = 120, AIM_COARSE_POWER = .5;
        /**
         * Shoot lock (BioBuzzTeleOp): only while aim is ON (G2 X, aim steering the heading) AND G1 LB (shoot) is held, the
         * robot holds the x/y where the lock started, so defense pushes are driven back. Aim keeps the heading as usual;
         * the left stick is ignored until LB is released. Our own controller, not Pedro's hold. false = drive normally.
         */
        public static boolean SHOOT_LOCK = true;
        /**
         * Shoot lock uses the TUNED Pedro foresight constants (Constants.foresightConfig: forward/strafe translational P +
         * linear/quadratic brake coefficients) via aimv3.PositionLock, so there are no new gains to tune.
         * LOCK_STRENGTH scales that output (1 = Pedro's own gains; like HEADING_STRENGTH for aim), LOCK_MAX_POWER caps the
         * translation power, and inside LOCK_TOL_IN inches (robot nearly still) it does nothing (no buzzing). Live-editable.
         */
        public static double LOCK_STRENGTH = 1, LOCK_MAX_POWER = 1, LOCK_TOL_IN = .5;

        // ---- BioBuzzAimTest (no gamepad) ----
        /**
         * Blue Auto start (launcher heading). Red is this rotated 180 deg about FIELD_CENTER (the field is rotationally symmetric).
         * 2026-12-11: robot (18 in) flush against its alliance wall, centred on its hive half's axis:
         * blue = (144 - 59.258, 144 - 9) = (84.742, 135, -90 deg)  =>  red = (59.258, 9, 90 deg). Was 82.5 / 132.4.
         * Keep in sync with autos.OneTipAuto.RED_START.
         */
        public static double BLUE_START_X = 84.742, BLUE_START_Y = 135, BLUE_START_HEADING_DEG = -90, FIELD_CENTER = 72;
        /**
         * Where the robot actually sits, in Pedro inches/degrees (launcher heading). NaN = Auto handoff, else the alliance's Auto start.
         */
        public static double AIM_TEST_X = Double.NaN, AIM_TEST_Y = Double.NaN, AIM_TEST_HEADING_DEG = Double.NaN;
        /**
         * Seconds to wait after START (step back), seconds before it stops by itself, and a turn power cap.
         */
        public static double AIM_TEST_DELAY_S = 2, AIM_TEST_MAX_S = 20, AIM_TEST_MAX_TURN = .4;

        // ---- flower intake (300-degree servo). NaN = not measured yet: toggle does nothing. ----
        // Measured with ServoZeroer 2026-12-10: up (start) = position 0.520, down (toggle) = position 0.120.
        public static double FLOWER_UP_DEG = .520 * 300, FLOWER_DOWN_DEG = .120 * 300, FLOWER_RANGE_DEG = 300;
        /**
         * FieldC: intake servos run only while the flower is up.
         */
        public static boolean FLOWER_START_UP = true;

        // ---- manual hood (BioBuzzTeleOp G2 D-pad), raw servo position 0..1, always kept inside RobotConfig HOOD_SERVO_TOP..BOTTOM ----
        /** Servo position change per D-pad press / hold. */
        public static double HOOD_MANUAL_STEP = .01;
        /** Initial manual hood servo position at START (.255 = midpoint between .030 top and .480 bottom). */
        public static double HOOD_MANUAL_START = .255;

        // ---- defense arm (FieldC: -30 / 90 degrees on a 300-degree servo; -30 clips to position 0) ----
        public static double DEFENSE_UP_DEG = -30, DEFENSE_DOWN_DEG = 90, DEFENSE_RANGE_DEG = 300;
    }
}
