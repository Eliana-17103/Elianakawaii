package org.firstinspires.ftc.teamcode.balltrackingv1;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.aimv3.RobotConfig;

/**
 * Every balltrackingv1 tunable. All non-final fields are live-editable in Panels.
 * <p>
 * Units: inches, degrees (converted where used), seconds, motor power [-1, 1].
 * Frames: Pedro field (0..144 in), robot frame forward = LAUNCHER side, left = +y, heading CCW+.
 */
@Configurable
public final class TrackingConstants {
    private TrackingConstants() {
    }

    // ===================== Game piece / Limelight pipelines =====================

    /** What we are hunting. Each piece has its own Limelight color pipeline (see LIMELIGHT_PIPELINES.md). */
    public enum GamePiece {POLLEN, NECTAR}

    public static GamePiece TARGET_PIECE = GamePiece.POLLEN;
    /** Limelight pipeline slots. aimv3 uses RobotConfig.LL_PIPELINE (3) for Hive AprilTags; don't reuse it. */
    // TODO: CALIBRATE - set to the slots you actually save the color pipelines in
    public static int POLLEN_PIPELINE = 1, NECTAR_PIPELINE = 2;

    public static int pipeline() {
        return TARGET_PIECE == GamePiece.NECTAR ? NECTAR_PIPELINE : POLLEN_PIPELINE;
    }

    public static double pieceRadius() {
        return TARGET_PIECE == GamePiece.NECTAR ? RobotConfig.NECTAR_RADIUS : RobotConfig.POLLEN_RADIUS;
    }

    // ===================== Limelight mounting (NOT FINALIZED) =====================
    /**
     * Direction the camera looks, relative to the robot's LAUNCHER (Pedro forward), CCW positive.
     * 0 = launcher side, 180 = intake side, 90 = left side, 270 = right side.
     */
    // TODO: CALIBRATE - mounting side not decided yet
    public static double CAMERA_MOUNT_HEADING_OFFSET = 180;
    /** Lens height above the field tiles. */
    // TODO: CALIBRATE
    public static double CAMERA_HEIGHT_INCHES = 10;
    /** Lens pitch. Negative = tilted DOWN toward the floor (it must look down to range balls). */
    // TODO: CALIBRATE
    public static double CAMERA_PITCH_DEGREES = -20;
    /** Lens position relative to the robot center, robot frame (forward = launcher side, left = +). */
    // TODO: CALIBRATE
    public static double CAMERA_FORWARD_INCHES = -8, CAMERA_LEFT_INCHES = 0;
    /** Limelight 3A field of view (datasheet ~54.5 x 42). Used to decide if a remembered ball SHOULD be visible. */
    // TODO: CALIBRATE - confirm for your Limelight resolution setting
    public static double CAMERA_HFOV_DEG = 54.5, CAMERA_VFOV_DEG = 42;

    // ===================== Detection filtering =====================
    /** Frames older than this (Control Hub receipt staleness) are ignored. */
    public static double LL_MAX_STALE_MS = 150;
    /** Ignore blobs smaller than this (% of image). Kills single-pixel noise. */
    public static double MIN_TARGET_AREA = 0.05;
    /** Projections farther than this are too inaccurate to trust. */
    public static double MAX_TRACK_RANGE_IN = 90;
    /** Rays must point at least this far below the horizon, otherwise range blows up. */
    public static double MIN_DEPRESSION_DEG = 3;

    // ===================== Field memory =====================
    /** A new sighting within this distance of a remembered ball updates it instead of adding a new one. */
    public static double ASSOCIATION_GATE_IN = 8;
    /** How much each new sighting moves a remembered ball (0 = never, 1 = jump to newest). */
    public static double MEMORY_BLEND = 0.4;
    /** Sightings needed before a ball is trusted enough to drive to. */
    public static int MIN_HITS = 2;
    /** Remove a ball after it SHOULD have been visible this long but wasn't (bumped / already taken). */
    public static double MISS_REMOVE_S = 0.6;
    /** Edge margin inside the FOV for "should be visible" checks. */
    public static double FOV_MARGIN_DEG = 4;
    /** Sightings this close to the robot center are ignored (balls already in / under the robot). */
    public static double SELF_IGNORE_IN = 13;

    // ===================== Robot geometry =====================
    /** 18 x 18 footprint. */
    public static double ROBOT_LENGTH_IN = 18, ROBOT_WIDTH_IN = 18;
    /** Robot heading that puts the INTAKE toward a target = bearing + this. Intake is the rear. */
    public static double INTAKE_HEADING_OFFSET_DEG = 180;
    /** Robot center to intake mouth. */
    // TODO: CALIBRATE
    public static double INTAKE_REACH_IN = 9;
    /** How far past the mouth we drive the ball's center into the intake. */
    // TODO: CALIBRATE
    public static double INTAKE_OVERDRIVE_IN = 3;
    public static double FIELD_SIZE_IN = 144;
    /** Robot bumper never planned closer than this to a wall. */
    public static double WALL_CLEARANCE_IN = 1;
    /** Balls this close to a wall get a straight-on (perpendicular) approach from a staging point. */
    public static double NEAR_WALL_IN = 14;
    /** Staging point distance (robot center to ball) for wall balls. Leaves room to rotate (half diagonal ~12.7"). */
    public static double STAGE_DISTANCE_IN = 22;
    /** A planned capture may miss the ball center by this much after wall clamping and still count as reachable. */
    public static double REACH_SLOP_IN = 3;

    // ===================== Capacity / timing =====================
    public static int CAPACITY = 4;
    /** Stop hunting and go score after this many seconds of autonomous. */
    public static double COLLECT_TIMEOUT_S = 22;
    /** Hard stop: all motors off. */
    public static double AUTO_LENGTH_S = 29.5;

    // ===================== Sweep =====================
    public static double SWEEP_DEGREES = 360, SWEEP_TURN_POWER = 0.3, SWEEP_TIMEOUT_S = 5;
    /** Extra sweeps allowed when memory runs dry before giving up and scoring. */
    public static int MAX_RESWEEPS = 2;

    // ===================== Drive / approach =====================
    /** Heading-controller strength multiplier (HeadingLock) and turn cap. */
    public static double TURN_STRENGTH = 0.7, MAX_TURN_POWER = 0.6;
    /** Turn first until intake is within this of the target bearing. */
    public static double ALIGN_TOL_DEG = 8;
    /** Translation: power = KP * distance, clamped to [MIN, MAX]. */
    public static double DRIVE_KP = 0.04, DRIVE_MIN_POWER = 0.15, DRIVE_MAX_POWER = 0.5;
    /** Slower cap for the final approach into a ball. */
    public static double APPROACH_MAX_POWER = 0.35;
    /** Translation fades out as heading error grows past ALIGN_TOL (so we don't sideswipe a ball). */
    public static double HEADING_FADE_DEG = 25;
    /** Within this, a staging point / capture point counts as reached. */
    public static double POSITION_TOL_IN = 2;
    /** Approach direction stops tracking the robot once this close (prevents spinning around the ball). */
    public static double FREEZE_DIRECTION_IN = 14;
    /** Start the intake when the mouth is this close to the ball. */
    public static double INTAKE_ON_DISTANCE_IN = 20;
    /** Give up on a single ball after this long (then try another; MAX_ATTEMPTS per ball). */
    public static double APPROACH_TIMEOUT_S = 4;
    public static int MAX_ATTEMPTS = 2;

    // ===================== Intake / possession (lenient: our sensors are noisy) =====================
    public static double INTAKE_POWER = -1.0; // negative = in (measured 2026-12-04)
    /** Read intake current for possession. false = timer only. */
    public static boolean USE_CURRENT = true;
    /** Current must exceed the running baseline by this many amps... */
    // TODO: CALIBRATE - watch "intake amps" in telemetry while grabbing a ball
    public static double CURRENT_SPIKE_AMPS = 0.8;
    /** ...for this long. */
    public static double CURRENT_SPIKE_S = 0.06;
    /** Ignore the motor's start-up surge for this long after the intake turns on. */
    public static double CURRENT_IGNORE_S = 0.3;
    /** Baseline smoothing time constant. */
    public static double CURRENT_BASELINE_TAU_S = 0.4;
    /** Lenient fallback: after the mouth reached the ball, count it anyway after this long. */
    public static double POSSESSION_FALLBACK_S = 0.5;
    /** While confirming, creep this far past the capture point. */
    public static double CONFIRM_CREEP_IN = 3;
    /** Keep the intake running this long after a confirm so the ball seats. */
    public static double INTAKE_SEAT_S = 0.3;

    // ===================== Scoring handoff (drive + aim only, never fires) =====================
    /** BLUE scoring pose, Pedro inches. Red is rotated 180 deg about the field center. NaN = aim from where we stop. */
    // TODO: CALIBRATE
    public static double BLUE_SCORE_X = Double.NaN, BLUE_SCORE_Y = Double.NaN;
    public static double SCORE_HEADING_TOL_DEG = 2, SCORE_SETTLE_S = 0.5;

    // ===================== Start pose =====================
    /** NaN = alliance Auto start from TeleOpConfig (BLUE_START_*, mirrored for red). Launcher heading. */
    public static double START_X = Double.NaN, START_Y = Double.NaN, START_HEADING_DEG = Double.NaN;

    // ===================== BallTrackingVisionTest =====================
    /** Put ONE ball straight out from the lens at this measured floor distance (lens to ball center) to solve pitch. NaN = off. */
    public static double CAL_BALL_DISTANCE_IN = Double.NaN;

    // ===================== Telemetry =====================
    /** Max remembered balls listed in telemetry. */
    public static int TELEMETRY_TARGETS = 6;
}
