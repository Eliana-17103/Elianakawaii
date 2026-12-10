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
    // Control Hub mounting (corrected 2026-12-10): REV logo faces FORWARD, USB port faces the robot's LEFT.
    // (BACKWARD + RIGHT from 2026-12-09 was wrong.)
    public static final RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.FORWARD;
    public static final RevHubOrientationOnRobot.UsbFacingDirection IMU_USB = RevHubOrientationOnRobot.UsbFacingDirection.LEFT;

    /**
     * The alliance's Auto start pose {x, y, headingRad}. Red = blue rotated 180 deg about the field center.
     */
    public static double[] allianceStart(boolean red) {
        double x = Tuning.BLUE_START_X, y = Tuning.BLUE_START_Y, h = Math.toRadians(Tuning.BLUE_START_HEADING_DEG), c = Tuning.FIELD_CENTER;
        return red ? new double[]{2 * c - x, 2 * c - y, org.firstinspires.ftc.teamcode.aimv3.Vec.wrap(h + Math.PI)} : new double[]{x, y, h};
    }

    // ===== Panels surface: ONLY these mutable fields are live-editable (fullpanels / configurables 1.0+) =====
    @Configurable
    public static final class Tuning {
        private Tuning() {
        }

        // ---- drive (FieldC values) ----
        public static double DEADZONE = .05, NORMAL_SPEED = 1.0, SLOW_SPEED = .35, STRAFE_BOOST = 1.1;
        /**
         * Field-centric heading = IMU yaw + this. 0 = the way the robot faces at START (or Options) is "away from the driver".
         * Math.PI = the robot's back is its driving front (FieldC). Measured 2026-12-10 with the Pinpoint heading source:
         * 0 drove both stick axes backwards, Math.PI is correct. (0 had looked right earlier with the misconfigured hub IMU.)
         * Math.PI flips forward/back and left/right together; rotation is unaffected.
         */
        public static double DRIVE_HEADING_OFFSET = Math.PI;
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

        // ---- BioBuzzAimTest (no gamepad) ----
        /**
         * Blue Auto start (launcher heading). Red is this rotated 180 deg about FIELD_CENTER (the field is rotationally symmetric).
         */
        public static double BLUE_START_X = 82.5, BLUE_START_Y = 132.4, BLUE_START_HEADING_DEG = -90, FIELD_CENTER = 72;
        /**
         * Where the robot actually sits, in Pedro inches/degrees (launcher heading). NaN = Auto handoff, else the alliance's Auto start.
         */
        public static double AIM_TEST_X = Double.NaN, AIM_TEST_Y = Double.NaN, AIM_TEST_HEADING_DEG = Double.NaN;
        /**
         * Seconds to wait after START (step back), seconds before it stops by itself, and a turn power cap.
         */
        public static double AIM_TEST_DELAY_S = 2, AIM_TEST_MAX_S = 20, AIM_TEST_MAX_TURN = .4;

        // ---- flower intake (300-degree servo). NaN = not measured yet: toggle does nothing. ----
        public static double FLOWER_UP_DEG = Double.NaN, FLOWER_DOWN_DEG = Double.NaN, FLOWER_RANGE_DEG = 300;
        /**
         * FieldC: intake servos run only while the flower is up.
         */
        public static boolean FLOWER_START_UP = true;

        // ---- defense arm (FieldC: -30 / 90 degrees on a 300-degree servo; -30 clips to position 0) ----
        public static double DEFENSE_UP_DEG = -30, DEFENSE_DOWN_DEG = 90, DEFENSE_RANGE_DEG = 300;
    }
}
