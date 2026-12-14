package org.firstinspires.ftc.teamcode.aimv3;

import com.bylazar.configurables.annotations.Configurable;

import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;

/**
 * All robot/field assumptions live here. No dummy calibration can enable firing.
 */
public final class RobotConfig {
    private RobotConfig() {
    }

    public enum Alliance {RED, BLUE}

    public enum Camera {OFF, WEBCAM, LIMELIGHT}

    public enum StartCell {CAD_DEFAULT, AUDIENCE, SCORING}

    /**
     * PRECISION: every pulse waits for full RPM/hood readiness. RAPID: first pulse waits; later pulses use a wider RPM window.
     */
    public enum FireMode {PRECISION, RAPID}

    public enum Interp {PCHIP, LINEAR, POLY}

    /**
     * UNCHANGED leaves whatever Pedro/your code configured. AUTO is safe with any read order.
     */
    public enum BulkCaching {UNCHANGED, AUTO}

    // ===== BUILD-ONLY hardware names, start pose and verification =====
    public static final String WEBCAM = "thriftycam", LIMELIGHT = "limelight", FLYWHEEL = "launcher", HOOD = "hood", FEEDER = "transfer"; // names from the FieldC TeleOp
    // TODO: Confirm Limelight pipeline index
    public static final int LL_PIPELINE = 3;
    // SHOOTER/FEEDER: the launcher + transfer hardware is proven by the FieldC TeleOp. Auto-shot still needs a calibration profile and FIELD_VERIFIED.
    // TODO: Confirm and set true once physical subsystem calibration and field testing are verified
    public static final boolean FIELD_VERIFIED = true, SHOOTER_VERIFIED = true, CAMERA_VERIFIED = false, FEEDER_VERIFIED = true;
    public static final Vec START = new Vec(72, 9, 0); // x,y,heading; intentionally unconfirmed
    // TODO: Confirm and set true once autonomous starting pose is verified
    public static final boolean START_VERIFIED = true; // turned on 2026-12-09: BioBuzzTeleOp trusts START when there is no Auto handoff
    // TODO: Confirm Auto-to-TeleOp pose handoff timeout duration in seconds
    public static final double POSE_HANDOFF_S = 30; // Auto -> TeleOp pose expiry
    // TODO: Confirm field-centric heading offset angle and driver axis direction signs
    public static final double FIELD_OFFSET_RAD = 0, DRIVER_STRAFE_SIGN = 1, DRIVER_TURN_SIGN = 1;

    // ===== BUILD-ONLY CAD geometry =====
    // TODO: Confirm pivot axis angle in Pedro frame
    public static final double PIVOT_AXIS_RAD = 0; // verify in Pedro frame
    // TODO: Confirm Red alliance low axis and audience side arm direction polarity
    public static final boolean RED_LOW_AXIS = true, AUDIENCE_POSITIVE_ARM = false;
    // TODO: Confirm physical Hive axis offset distance in inches
    public static final double HIVE_AXIS_OFFSET = 25.5 / 2; // manual 9-10, not frame width/4
    // TODO: Confirm Hive target opening outward position from CAD/measurements
    public static final double OPENING_OUTWARD = 16.4436; // CAD inner-rim polygon centroid
    // TODO: Confirm Hive target opening Z height above field tiles in inches
    public static final double OPENING_Z = 58.3817; // CAD inner-rim polygon centroid, inches above tiles
    // TODO: Confirm target opening plane tilt angle in degrees
    public static final double OPENING_PLANE_DEG = 60; // STEP planar front-rib normal; NOT a projectile descent requirement
    // TODO: Confirm Hive target depth dimension in inches
    public static final double DEPTH = 12.0179;
    // TODO: Confirm physical robot pivot height in inches
    public static final double PIVOT_HEIGHT = 43.9497;
    // TODO: Confirm Hive center shift offset in inches
    public static final double HIVE_CENTER_SHIFT = .00836; // STEP X offset of pair relative to tile center
    // TODO: Confirm Pollen and Nectar ball radii in inches
    public static final double POLLEN_RADIUS = 1.4, NECTAR_RADIUS = 1.8;

    // ===== BUILD-ONLY shooter mechanics =====
    // Launcher exit relative to robot center (forward, left, exit height in inches). Rough measurement 2026-12-11.
    // left = -8 mm (-0.315 in): launcher sits 8 mm to the robot's RIGHT (measured 2026-12-12).
    public static final Vec SHOOTER = new Vec(.6, -8 / 25.4, 11); // forward (+ = toward the launcher/intake side), left (+ = robot's left), exit height
    // Keep 0: the launcher should BE Pedro's front. If it is not, fix the Pedro Constants (see README, "Robot frame")
    // and use BioBuzzFrameCheck to confirm. A nonzero yaw makes every start pose and path heading differ from the launcher heading.
    // TODO: Confirm launcher mounting yaw angle relative to robot forward direction
    public static final double SHOOTER_YAW = 0;
    // TODO: Measure and confirm flywheel motor encoder ticks per rev, max RPM under load, and min operable RPM
    public static final double TICKS_PER_FLYWHEEL_REV = 28, MAX_RPM = 6000, MIN_RPM = 100; // MAX_RPM: use loaded, low-battery reachable speed
    // ---- hood: RAW SERVO POSITION everywhere in aimv3 (calibration table, limits, tolerances, telemetry) ----
    // Hood servo travel limits, re-measured 2026-12-11 (was .430 top / .920 bottom). Bottom is still the HIGHER number,
    // so "up" = smaller number everywhere. Every hood setPosition goes through clampHoodServo(), so nothing can drive
    // the hood past these.
    public static final double HOOD_SERVO_BOTTOM = .480, HOOD_SERVO_TOP = .030;
    /** Hood limits in servo position = the measured travel (declared after HOOD_SERVO_* on purpose). */
    public static final double HOOD_MIN = Math.min(HOOD_SERVO_TOP, HOOD_SERVO_BOTTOM), HOOD_MAX = Math.max(HOOD_SERVO_TOP, HOOD_SERVO_BOTTOM);
    /** false (2026-12-10): LauncherController drives the "hood" servo from the calibration table. */
    public static final boolean HOOD_FIXED_HARDWARE = false;
    /** Only used when HOOD_FIXED_HARDWARE: the servo position every profile hood value must match. */
    public static final double FIXED_HOOD_POS = HOOD_SERVO_BOTTOM;

    /** Clamps a hood servo position into [HOOD_SERVO_TOP, HOOD_SERVO_BOTTOM]; NaN for non-finite input (caller must not move the servo). */
    public static double clampHoodServo(double position) {
        if (!Double.isFinite(position)) return Double.NaN;
        double lo = Math.min(HOOD_SERVO_TOP, HOOD_SERVO_BOTTOM), hi = Math.max(HOOD_SERVO_TOP, HOOD_SERVO_BOTTOM);
        return Math.max(lo, Math.min(hi, position));
    }
    // Measured 2026-12-09 with LauncherPFTunerStandalone: false spun the flywheel backwards, true launches.
    // Every launcher user (LauncherController, LauncherPFTuner, SystemsTestTeleOp) reads this one flag.
    public static final boolean FLYWHEEL_REVERSED = true;
    public static final double FEED_DIRECTION = 1; // measured on robot 2026-12-04 (-1 fed backwards); rebuild to change

    // ===== BUILD-ONLY camera mounting / intrinsics =====
    // Resolution MUST match the calibration below (principal point ~ (640, 360) => 1280x720).
    public static final int WEBCAM_WIDTH = 1280, WEBCAM_HEIGHT = 720;
    // ThriftyCam intrinsics @ 1280x720, from calibration.xml (2026-12-11). Only valid at 1280x720:
    // recalibrate if resolution changes. Previous 640x480 ChArUco values: 463.295, 463.154, 316.284, 237.313.
    // Distortion (not used by AprilTagProcessor, kept for reference): k1=0.12959790348 k2=-0.243645617197
    // p1=-0.00048480106098 p2=0.000252603544172 k3=0.0914690467978.
    public static final double WEBCAM_FX = 742.690674232, WEBCAM_FY = 742.690674232,
            WEBCAM_CX = 635.553031308, WEBCAM_CY = 356.320772923;
    // Camera lens offset from robot center (forward, left, height in inches), measured 2026-12-11.
    public static final Vec CAMERA_OFFSET = new Vec(8.2, 0, 11.7); // robot frame
    // Camera mount (measured 2026-12-11): facing straight forward, lens pitched 40 deg UP from horizontal, zero roll.
    // Radians; positive pitch = up (Vec.pitch turns forward (1,0,0) toward +z).
    public static final double CAMERA_YAW = 0, CAMERA_PITCH = Math.toRadians(40);
    // Limelight: surveyed vector from each tag center to its own opening center when that cell is UP,
    // in Pedro WORLD axes, indexed id-30. Do NOT guess. Also measure acceptable up-tag Z range.
    // TODO: Survey and populate Limelight AprilTag to target opening offset vectors and tag Z height range
    public static final Vec[] LL_TAG_TO_OPENING = new Vec[16];
    public static final double LL_UP_TAG_Z_MIN = Double.NaN, LL_UP_TAG_Z_MAX = Double.NaN;

    // ===== Panels surface: ONLY these mutable fields are live-editable (fullpanels / configurables 1.0+) =====
    @Configurable
    public static final class Tuning {
        private Tuning() {
        }

        // ---- Match defaults — latched at START (BULK_CACHING at INIT) ----
        public static Alliance ALLIANCE = Alliance.RED;
        // TODO: Confirm default active camera type (OFF, WEBCAM, LIMELIGHT)
        public static Camera CAMERA = Camera.OFF;
        // false (2026-12-11): the POLLEN table is in, so aim ON (G2 X) + hold G1 LB = auto-shot. true = aim without firing.
        public static boolean AIM_ONLY = false;
        // TODO: Confirm default Shot-On-The-Move (SOTM) enable flag
        public static boolean DEFAULT_SOTM_ENABLED = false;
        // TODO: Confirm default autonomous start cell configuration
        public static StartCell START_CELL = StartCell.CAD_DEFAULT;
        public static Calibration.Ball DEFAULT_BALL = Calibration.Ball.POLLEN; // Calibration.Pollen table; NECTAR has no table yet
        // TODO: Confirm default firing mode (PRECISION vs RAPID)
        public static FireMode DEFAULT_FIRE_MODE = FireMode.PRECISION;
        // TODO: Confirm whether shot logging to disk should be enabled
        public static boolean LOG_SHOTS = false;
        public static int VOLLEY_SIZE = 4; // timed pulses, not confirmed ball count (G407: max 4 controlled)
        // TODO: Confirm whether to enable target depth trajectory modeling
        public static boolean ENABLE_DEPTH_MODEL = false; // validated center shots first
        // TODO: Confirm whether to enable outward aperture trajectory optimization
        public static boolean ENABLE_OUTWARD_OPTIMIZATION = false; // requires depth model
        public static BulkCaching BULK_CACHING = BulkCaching.AUTO;
        // TODO: Confirm telemetry refresh rate in Hz (0 = every loop)
        public static double TELEMETRY_HZ = 10; // 0 = every loop

        // ---- heading (Pedro foresight gains + HeadingLock) ----
        // TODO: Tune and confirm auto-aim heading strength and manual joystick override threshold
        public static double HEADING_STRENGTH = .5, MANUAL_OVERRIDE = .25;

        // ---- flywheel ----
        // Tuned 2026-12-09 with LauncherPFTunerStandalone (was 40 / 13.3). SDK velocity PIDF (TPS units); KF is the raw
        // measured F. If VOLTAGE_COMP_F is ever turned on, KF must be re-measured as "F at NOMINAL_VOLTAGE".
        public static double KP = 200, KI = 0, KD = 0, KF = 15.02;
        public static boolean VOLTAGE_COMP_F = false;
        public static double NOMINAL_VOLTAGE = 12, F_UPDATE_FRACTION = .03;
        // TODO: Confirm idle flywheel prespin RPM
        public static double PRESPIN_RPM = 0; // armed with no valid shot yet: spin here; 0 = wait for a solution. Afterwards the last valid RPM is held.
        public static boolean COAST_IDLE = true; // idle = RUN_WITHOUT_ENCODER + FLOAT + power 0
        // TODO: Confirm flywheel spin duration in seconds following an aborted pulse
        public static double ABORT_SPIN_S = .5; // keep wheel spinning after an aborted pulse
        // TODO: Confirm RPM error deadband tolerance
        public static double RPM_DEADBAND = 15;
        // TODO: Confirm minimum flywheel RPM required for manual feeding
        public static double MANUAL_FEED_MIN_RPM = 214; // manual mode feeds above this (FieldC: 100 ticks/s = 214 RPM at 28 ticks/rev)
        /**
         * BioBuzzTeleOp manual launcher (used whenever auto-shot is off). true = the flywheel spins at MANUAL_SPIN_RPM
         * for the whole TeleOp, and G1 LB runs the transfer once the wheel is above MANUAL_FEED_MIN_RPM.
         * Live-editable in Panels: set false to let the wheel coast.
         */
        public static boolean MANUAL_SPIN = true;
        public static double MANUAL_SPIN_RPM = 2000;

        // ---- hood ----
        // TODO: Confirm hood settling time, deadband, readiness tolerance, and step size
        // Servo-position units (full travel .030...480 = .45). Was .3 / .7 / 2 degrees; ~.01 servo per degree assumed.
        public static double HOOD_SETTLE_S = .25, HOOD_DEADBAND = .003, HOOD_READY_TOL = .007, HOOD_SETTLE_STEP = .02;

        /**
         * Auto-shot feeding. true (2026-12-11): the shoot button IS the transfer: once the first ball is ready (RPM,
         * hood, aim), the transfer runs nonstop while the button is held, like manual mode, with RPM + hood still set
         * from the table. Stops on release, aim off, or an invalid shot. false = timed pulses (settings below).
         */
        public static boolean CONTINUOUS_FEED = true;

        // ---- feed timing: PRECISION (pollen = unprefixed, nectar = NECTAR_) ----
        // TODO: Measure and confirm delay in seconds from feeder command to ball release
        public static double RELEASE_DELAY = .10; // feeder command to ball release, seconds
        // TODO: Tune and confirm Pollen feed motor power, pulse duration, recovery time, ready time, and RPM tolerance
        public static double FEED_POWER = 1, FEED_PULSE_S = .10, RECOVERY_S = .25, READY_S = .12, RPM_TOL = 60;
        // TODO: Tune and confirm Nectar feed pulse duration, recovery time, ready time, and RPM tolerance
        public static double NECTAR_FEED_PULSE_S = .10, NECTAR_RECOVERY_S = .25, NECTAR_READY_S = .12, NECTAR_RPM_TOL = 60;
        // TODO: Confirm minimum feeder-off interval between pulses
        public static double MIN_OFF_S = .03; // minimum feeder-off time between pulses in any mode

        // ---- feed timing: RAPID (target ~0.6 s / 4 balls excluding spin-up; unmeasured) ----
        // TODO: Tune and confirm Rapid mode Pollen pulse duration, off time, and allowed RPM drop
        public static double RAPID_PULSE_S = .09, RAPID_OFF_S = .06, RAPID_RPM_DROP = 250;
        // TODO: Tune and confirm Rapid mode Nectar pulse duration, off time, and allowed RPM drop
        public static double NECTAR_RAPID_PULSE_S = .10, NECTAR_RAPID_OFF_S = .07, NECTAR_RAPID_RPM_DROP = 300;
        // TODO: Confirm whether feeder pulse should end early on loop timing overshoot
        public static boolean FEED_END_EARLY = true; // end pulse when the next loop would overshoot more than this one undershoots

        // ---- SOTM / solver ----
        // Extra clearance (inches) between the ball's edge and the opening's rim, on top of the ball radius. Was 1, then 2.75.
        // Limits how far AIM_DEPTH_IN (and the outward search) may move the aim point from the opening center.
        // Panels: RobotConfig > Tuning > MARGIN (allowed 0-4).
        public static double MARGIN = 3;
        /**
         * Aim at a point this many inches (horizontal) BEHIND the opening center instead of at the center itself.
         * From an angle, a ball through the exact center keeps travelling sideways inside the hive and ends up in the
         * far corner; aiming deeper moves the crossing point toward your side so the ball stays centered in the box.
         * Straight-on shots are unchanged. The shift is clamped so the ball keeps POLLEN_RADIUS + MARGIN from the rim.
         * 0 = old behaviour (aim at the opening center). Live-editable.
         */
        public static double AIM_DEPTH_IN = 0;
        // TODO: Confirm maximum allowable pose age in seconds for shot solver
        public static double MAX_POSE_AGE_S = .12; // reject stale odometry before feeding
        // TODO: Tune and confirm SOTM motion boundaries (max lead, angular vel, speed limits, lateral tolerance)
        public static double MAX_LEAD = 60, MAX_OMEGA = 1.5, MAX_STATIC_SPEED = 2, MAX_SPEED = 60, LATERAL_TOL = 1.5;
        // TODO: Tune and confirm motion velocity deadbands and filter time constant
        public static double VELOCITY_DEADBAND = 1, OMEGA_DEADBAND = .04, VELOCITY_FILTER_TAU = .035;
        // TODO: Confirm velocity spike threshold, gain factor, and max delta time
        public static double VELOCITY_JUMP = 10, VELOCITY_JUMP_GAIN = .8, MOTION_MAX_DT = .2;
        // TODO: Confirm acceleration calculation enable flag, filter tau, max linear & angular acceleration
        public static boolean USE_ACCELERATION = false;
        public static double ACCEL_FILTER_TAU = .08, MAX_ACCEL = 150, MAX_ALPHA = 8;
        // TODO: Confirm numerical trajectory solver iteration steps and tolerance thresholds
        public static int ROOT_SCAN = 48, HEADING_ITERS = 30, BISECT_ITERS = 35;
        public static double ROOT_TOL = .02, ROOT_ACCEPT_TOL = .03;
        // TODO: Confirm trajectory grid search time budget, frequency, grid step, and scoring weights
        public static double SOLVER_BUDGET_MS = 2; // per-loop budget for the outward grid (spread over loops, paused while feeding); center/cached always solved
        public static double OPTIMIZER_HZ = 15, GRID_STEP = 1.5, SCORE_A = 100, SCORE_B = 80;
        public static int GRID_RADIUS = 4;
        /**
         * Flight-time model. false (default): stationary shots straight from the table (distance -> RPM + hood), no
         * time of flight needed; SOTM is refused. true: needs a measured TOF column; enables SOTM lead and the entry
         * clearance/angle check. Read when the profile is built (START / ball change).
         */
        public static boolean USE_TOF = false;
        public static Interp TABLE_INTERP = Interp.PCHIP;
        public static int POLY_DEGREE = 2; // applied when a profile is built

        // ---- vision tuning (checked only while a camera is enabled) ----
        // TODO: Tune and confirm vision processing parameters (Kalman filter gates, age limits, z-height bounds, camera roll angles)
        public static double MAX_VISION_AGE = .25, VISION_HOLD = .45;
        // TargetKalman is 2D (x/y): KALMAN_Q in in^2/s per axis; KALMAN_GATE = chi-square(2 dof) 99.9% point (was 16.27 for 3D).
        public static double KALMAN_Q = .5, KALMAN_GATE = 13.82, VISION_MAX_SIGMA = 30;
        // VISION_Z_MIN/MAX: height window for UP-cell evidence (which cell to track). VISION_Z_WARN: telemetry warns when the
        // smoothed camera z differs from OPENING_Z by more than this (camera pitch / height wrong).
        public static double CELL_CONSISTENCY = 8, VISION_Z_MIN = 45, VISION_Z_MAX = 75, VISION_Z_WARN = 4, VISION_MAX_OMEGA = 3;
        public static double VISION_MAX_OFFSET = 18, TARGET_SLEW = 35, CELL_CONFIRM_WINDOW = .35, DOWN_Z_MAX = 90;
        public static int CELL_CONFIRM_FRAMES = 2, VISION_SEED_FRAMES = 2;
        public static double WEBCAM_SIGMA_BASE = 1, WEBCAM_SIGMA_RANGE = .0005, LL_SIGMA_BASE = 2, LL_SIGMA_RANGE = .0008;
        public static double CAMERA_MAX_RANGE = 120, WEBCAM_UP_ROLL = 70, WEBCAM_DOWN_ROLL = 110;
        public static double LL_MAX_STALE_MS = 150;

        // ---- calibration OpMode ----
        // TODO: Confirm step sizes for manual shooter calibration OpMode
        public static double CAL_RPM_STEP = 40, CAL_RPM_FINE_STEP = 20, CAL_HOOD_STEP = .01; // hood: servo position
    }

    // ===== Match snapshot: optional Panels edits only affect next START =====
    private static Alliance activeAlliance = ALLIANCE;
    private static boolean depthActive, outwardActive;
    private static StartCell activeCell = StartCell.CAD_DEFAULT;
    private static boolean hiveMirrored;

    /**
     * True when this match's hive targets are reflected about the field's vertical center line x = 72 (the mirrored
     * Autos). Every latchMatch() clears it; a mirrored Auto turns it back on right after its latchMatch().
     */
    public static boolean hiveMirrored() {
        return hiveMirrored;
    }

    public static void mirrorHive(boolean mirrored) {
        hiveMirrored = mirrored;
    }

    public static StartCell startCell() {
        return activeCell;
    }

    public static Alliance alliance() {
        return activeAlliance;
    }

    public static boolean depth() {
        return depthActive || outwardActive;
    }

    public static boolean outward() {
        return outwardActive;
    }

    public static void latchMatch() {
        activeAlliance = ALLIANCE == null ? Alliance.RED : ALLIANCE;
        activeCell = START_CELL == null ? StartCell.CAD_DEFAULT : START_CELL;
        hiveMirrored = false; // only a mirrored Auto turns this on (after latchMatch)
        depthActive = ENABLE_DEPTH_MODEL;
        outwardActive = ENABLE_OUTWARD_OPTIMIZATION;
    }

    // ===== Validation, per subsystem. A disabled feature's settings are never checked,
    // and one subsystem's bad value never disables another. Fail closed, never NaN power. =====

    /**
     * Field-centric driving and manual override; always needed.
     */
    public static boolean driveValid() {
        return between(MANUAL_OVERRIDE, .05, 1);
    }

    public static boolean headingValid() {
        return between(HEADING_STRENGTH, 0, 1);
    }

    public static boolean motionValid() {
        return between(MAX_POSE_AGE_S, .02, .5) && between(VELOCITY_DEADBAND, 0, 5) && between(OMEGA_DEADBAND, 0, .5)
                && between(VELOCITY_FILTER_TAU, 0, .5) && between(VELOCITY_JUMP, 0, 100) && between(VELOCITY_JUMP_GAIN, 0, 1) && between(MOTION_MAX_DT, .02, 1)
                && (!USE_ACCELERATION || (between(ACCEL_FILTER_TAU, .001, 1) && between(MAX_ACCEL, 0, 400) && between(MAX_ALPHA, 0, 30)));
    }

    public static boolean solverValid() {
        return between(RELEASE_DELAY, 0, .5) && between(MAX_LEAD, 0, 150) && between(MAX_OMEGA, 0, 10) && between(MAX_STATIC_SPEED, 0, 20)
                && between(MAX_SPEED, 0, 150) && between(LATERAL_TOL, .1, 10) && between(MARGIN, 0, 4) && between(AIM_DEPTH_IN, 0, 15)
                && ROOT_SCAN >= 8 && ROOT_SCAN <= 96 && HEADING_ITERS >= 5 && HEADING_ITERS <= 100 && BISECT_ITERS >= 5 && BISECT_ITERS <= 60
                && between(ROOT_TOL, .001, .5) && between(ROOT_ACCEPT_TOL, ROOT_TOL, 1) && TABLE_INTERP != null && POLY_DEGREE >= 1 && POLY_DEGREE <= 3
                && (!outward() || (between(SOLVER_BUDGET_MS, .5, 40) && between(OPTIMIZER_HZ, 1, 50) && between(GRID_STEP, .25, 4)
                && GRID_RADIUS >= 0 && GRID_RADIUS <= 6 && between(SCORE_A, 0, 10000) && between(SCORE_B, 0, 10000)));
    }

    /**
     * Everything the auto-aim path needs (vision excluded: invalid vision degrades to odometry).
     */
    public static boolean aimValid() {
        return driveValid() && headingValid() && motionValid() && solverValid();
    }

    /**
     * Checked only while a camera is enabled. Invalid -> observations ignored, odometry targeting continues.
     */
    public static boolean visionValid() {
        return between(MAX_VISION_AGE, .01, .9) && between(VISION_HOLD, 0, 2) && between(KALMAN_Q, 0, 100)
                && between(KALMAN_GATE, 1, 100) && between(VISION_MAX_SIGMA, .1, 100) && between(CELL_CONSISTENCY, .1, 30)
                && between(VISION_Z_MIN, 0, 100) && between(VISION_Z_MAX, VISION_Z_MIN, 120) && between(VISION_MAX_OMEGA, 0, 10)
                && between(VISION_MAX_OFFSET, 1, 40) && between(TARGET_SLEW, 1, 200) && between(CELL_CONFIRM_WINDOW, .02, 2) && between(DOWN_Z_MAX, 1, 200)
                && CELL_CONFIRM_FRAMES >= 1 && CELL_CONFIRM_FRAMES <= 10 && VISION_SEED_FRAMES >= 1 && VISION_SEED_FRAMES <= 10
                && between(WEBCAM_SIGMA_BASE, .01, 30) && between(WEBCAM_SIGMA_RANGE, 0, .01)
                && between(LL_SIGMA_BASE, .01, 30) && between(LL_SIGMA_RANGE, 0, .01) && between(CAMERA_MAX_RANGE, 1, 200)
                && between(WEBCAM_UP_ROLL, 0, 90) && between(WEBCAM_DOWN_ROLL, 90, 180) && between(LL_MAX_STALE_MS, 1, 900);
    }

    /**
     * Flywheel, hood and feeder only. Aim/vision/heading edits can never stop the flywheel.
     */
    public static boolean launcherValid() {
        return Math.abs(FEED_DIRECTION) == 1 && between(KP, 0, 1000) && between(KI, 0, 1000) && between(KD, 0, 1000) && between(KF, 0, 1000)
                && (!VOLTAGE_COMP_F || (between(NOMINAL_VOLTAGE, 8, 15) && between(F_UPDATE_FRACTION, 0, .5)))
                && between(PRESPIN_RPM, 0, MAX_RPM) && (PRESPIN_RPM == 0 || PRESPIN_RPM >= MIN_RPM) && between(ABORT_SPIN_S, 0, 2)
                && between(RPM_DEADBAND, 0, Math.min(RPM_TOL, NECTAR_RPM_TOL))
                && between(HOOD_SETTLE_S, 0, 3) && between(HOOD_READY_TOL, .0005, .1) && between(HOOD_DEADBAND, 0, HOOD_READY_TOL) && between(HOOD_SETTLE_STEP, .001, .5)
                && between(FEED_POWER, 0, 1) && between(MIN_OFF_S, 0, 1)
                && profileValid(FEED_PULSE_S, RECOVERY_S, READY_S, RPM_TOL) && profileValid(NECTAR_FEED_PULSE_S, NECTAR_RECOVERY_S, NECTAR_READY_S, NECTAR_RPM_TOL)
                && between(RAPID_PULSE_S, .01, 2) && between(RAPID_OFF_S, 0, 5) && between(RAPID_RPM_DROP, 0, MAX_RPM)
                && between(NECTAR_RAPID_PULSE_S, .01, 2) && between(NECTAR_RAPID_OFF_S, 0, 5) && between(NECTAR_RAPID_RPM_DROP, 0, MAX_RPM)
                && between(MANUAL_FEED_MIN_RPM, 0, MAX_RPM);
    }

    private static boolean profileValid(double pulse, double recovery, double ready, double tol) {
        return between(pulse, .01, 2) && between(recovery, 0, 5) && between(ready, 0, 3) && between(tol, 1, MAX_RPM);
    }

    /**
     * OpMode-level settings that are not owned by a subsystem.
     */
    public static boolean opModeValid() {
        return between(TELEMETRY_HZ, 0, 100) && VOLLEY_SIZE >= 1 && VOLLEY_SIZE <= 8;
    }

    /**
     * Everything, for telemetry and backward compatibility. Do not use as an interlock.
     */
    public static boolean tuningValid() {
        return aimValid() && visionValid() && launcherValid() && opModeValid()
                && between(CAL_RPM_STEP, 1, 1000) && between(CAL_RPM_FINE_STEP, 1, 1000) && between(CAL_HOOD_STEP, .0005, .1);
    }

    static boolean between(double x, double a, double b) {
        return Double.isFinite(x) && x >= a && x <= b;
    }
}
