package org.firstinspires.ftc.teamcode.aimv3;

import com.bylazar.configurables.annotations.Configurable;
import static org.firstinspires.ftc.teamcode.aimv3.RobotConfig.Tuning.*;
/** All robot/field assumptions live here. No dummy calibration can enable firing. */
public final class RobotConfig {
    private RobotConfig(){}
    public enum Alliance {RED,BLUE}
    public enum Camera {OFF,WEBCAM,LIMELIGHT}
    public enum StartCell {CAD_DEFAULT,AUDIENCE,SCORING}
    public enum HeadingController {PEDRO,CUSTOM}
    /** PRECISION: every pulse waits for full RPM/hood readiness. RAPID: first pulse waits; later pulses use a wider RPM window. */
    public enum FireMode {PRECISION,RAPID}
    public enum Interp {PCHIP,LINEAR,POLY}
    /** UNCHANGED leaves whatever Pedro/your code configured. AUTO is safe with any read order. */
    public enum BulkCaching {UNCHANGED,AUTO}
    // ===== BUILD-ONLY hardware names, start pose and verification =====
    public static final String WEBCAM="thriftycam", LIMELIGHT="limelight", FLYWHEEL="launcher", HOOD="hood", FEEDER="transfer"; // names from the FieldC TeleOp
    public static final int LL_PIPELINE=3;
    // SHOOTER/FEEDER: the launcher + transfer hardware is proven by the FieldC TeleOp. Auto-shot still needs a calibration profile and FIELD_VERIFIED.
    public static final boolean FIELD_VERIFIED=false, SHOOTER_VERIFIED=true, CAMERA_VERIFIED=false, FEEDER_VERIFIED=true;
    public static final Vec START=new Vec(72,72,0); // x,y,heading; intentionally unconfirmed
    public static final boolean START_VERIFIED=false;
    public static final double POSE_HANDOFF_S=60; // Auto -> TeleOp pose expiry
    public static final double FIELD_OFFSET_RAD=0, DRIVER_STRAFE_SIGN=1, DRIVER_TURN_SIGN=1;
    // ===== BUILD-ONLY CAD geometry =====
    public static final double PIVOT_AXIS_RAD=0; // verify in Pedro frame
    public static final boolean RED_LOW_AXIS=true, AUDIENCE_POSITIVE_ARM=false;
    public static final double HIVE_AXIS_OFFSET=25.5/2; // manual 9-10, not frame width/4
    public static final double OPENING_OUTWARD=16.4436; // CAD inner-rim polygon centroid
    public static final double OPENING_Z=58.3817; // CAD inner-rim polygon centroid, inches above tiles
    public static final double OPENING_PLANE_DEG=60; // STEP planar front-rib normal; NOT a projectile descent requirement
    public static final double DEPTH=12.0179;
    public static final double PIVOT_HEIGHT=43.9497;
    public static final double HIVE_CENTER_SHIFT=.00836; // STEP X offset of pair relative to tile center
    public static final double POLLEN_RADIUS=1.4, NECTAR_RADIUS=1.8;
    // ===== BUILD-ONLY shooter mechanics =====
    public static final Vec SHOOTER=new Vec(0,0,14); // forward,left,exit height; measure
    // Keep 0: the launcher should BE Pedro's front. If it is not, fix the Pedro Constants (see README, "Robot frame")
    // and use BioBuzzFrameCheck to confirm. A nonzero yaw makes every start pose and path heading differ from the launcher heading.
    public static final double SHOOTER_YAW=0;
    public static final double TICKS_PER_FLYWHEEL_REV=28, MAX_RPM=6000, MIN_RPM=100; // MAX_RPM: use loaded, low-battery reachable speed
    public static final double HOOD_MIN=40,HOOD_MAX=87;
    // Measure linkage: monotonically ordered physical hood degrees and matching servo positions.
    public static final double[] HOOD_MAP_DEG={}, HOOD_MAP_SERVO={};
    public static final double FIXED_HOOD_DEG=65; // measure fixed physical hood
    public static final boolean HOOD_FIXED_HARDWARE=true; // FieldC robot has no hood servo
    public static final boolean FLYWHEEL_REVERSED=false; // measured motor direction
    public static final double FEED_DIRECTION=-1; // rebuild to change hardware polarity
    // ===== BUILD-ONLY camera mounting / intrinsics =====
    public static final int WEBCAM_WIDTH=640, WEBCAM_HEIGHT=480;
    public static final double WEBCAM_FX=Double.NaN, WEBCAM_FY=Double.NaN, WEBCAM_CX=Double.NaN, WEBCAM_CY=Double.NaN;
    public static final Vec CAMERA_OFFSET=new Vec(6,0,10); // robot frame; measure
    public static final double CAMERA_YAW=0,CAMERA_PITCH=0; // radians, positive up; mount with zero roll
    // Limelight: surveyed vector from each tag center to its own opening center when that cell is UP,
    // in Pedro WORLD axes, indexed id-30. Do NOT guess. Also measure acceptable up-tag Z range.
    public static final Vec[] LL_TAG_TO_OPENING=new Vec[16];
    public static final double LL_UP_TAG_Z_MIN=Double.NaN, LL_UP_TAG_Z_MAX=Double.NaN;
    // ===== Panels surface: ONLY these mutable fields are live-editable (fullpanels / configurables 1.0+) =====
    @Configurable
    public static final class Tuning {
        private Tuning(){}
        // ---- Match defaults — latched at START (BULK_CACHING at INIT) ----
        public static Alliance ALLIANCE=Alliance.RED;
        public static Camera CAMERA=Camera.OFF;
        public static boolean AIM_ONLY=true;
        public static boolean DEFAULT_SOTM_ENABLED=false;
        public static StartCell START_CELL=StartCell.CAD_DEFAULT;
        public static Calibration.Ball DEFAULT_BALL=Calibration.Ball.POLLEN;
        public static Calibration.Mode DEFAULT_SHOT_MODE=Calibration.Mode.VELOCITY_ONLY;
        public static FireMode DEFAULT_FIRE_MODE=FireMode.PRECISION;
        public static HeadingController HEADING_CONTROLLER=HeadingController.PEDRO;
        public static boolean LOG_SHOTS=false;
        public static int VOLLEY_SIZE=4; // timed pulses, not confirmed ball count (G407: max 4 controlled)
        public static boolean ENABLE_DEPTH_MODEL=false; // validated center shots first
        public static boolean ENABLE_OUTWARD_OPTIMIZATION=false; // requires depth model
        public static BulkCaching BULK_CACHING=BulkCaching.UNCHANGED;
        public static double TELEMETRY_HZ=10; // 0 = every loop
        // ---- heading tuning (HEAD_* checked only when CUSTOM is latched) ----
        public static double HEADING_STRENGTH=.5;
        public static double HEAD_KP=1.1, HEAD_KI=0, HEAD_KD=.08, HEAD_KF=.07, HEAD_KV=0;
        public static double HEAD_DEADBAND_DEG=.5, HEAD_F_RAMP_DEG=6, HEAD_MAX_POWER=.8, HEAD_SLEW=12, HEAD_I_LIMIT=.15;
        public static double HEAD_RATE_TAU=.05, HEAD_SETTLE_RATE=.05, MANUAL_OVERRIDE=.25;
        public static boolean HEAD_PREDICTIVE_BRAKE=false;
        // ---- flywheel ----
        public static double KP=40,KI=0,KD=0,KF=12.5; // SDK velocity PIDF (TPS units); FieldC TeleOp values
        public static boolean VOLTAGE_COMP_F=false; public static double NOMINAL_VOLTAGE=12, F_UPDATE_FRACTION=.03;
        public static boolean HOLD_SPIN_WHILE_ARMED=true; // invalid shot keeps last RPM while X held
        public static double PRESPIN_RPM=0; // used before the first valid shot; 0 = wait for a solution
        public static double INVALID_SPIN_HOLD=.35; // only when HOLD_SPIN_WHILE_ARMED=false
        public static boolean COAST_IDLE=true; // idle = RUN_WITHOUT_ENCODER + FLOAT + power 0
        public static double ABORT_SPIN_S=.3; // keep wheel spinning after an aborted pulse
        public static double RPM_DEADBAND=15;
        public static double MANUAL_FEED_MIN_RPM=214; // manual mode feeds above this (FieldC: 100 ticks/s = 214 RPM at 28 ticks/rev)
        // ---- hood ----
        public static double HOOD_SETTLE_S=.25, HOOD_DEADBAND=.3, HOOD_READY_TOL=.7, HOOD_SETTLE_STEP=2;
        // ---- feed timing: PRECISION (pollen = unprefixed, nectar = NECTAR_) ----
        public static double RELEASE_DELAY=.10; // feeder command to ball release, seconds
        public static double FEED_POWER=1, FEED_PULSE_S=.10, RECOVERY_S=.25, READY_S=.12, RPM_TOL=60;
        public static double NECTAR_FEED_PULSE_S=.10, NECTAR_RECOVERY_S=.25, NECTAR_READY_S=.12, NECTAR_RPM_TOL=60;
        public static double MIN_OFF_S=.03; // minimum feeder-off time between pulses in any mode
        // ---- feed timing: RAPID (target ~0.6 s / 4 balls excluding spin-up; unmeasured) ----
        public static double RAPID_PULSE_S=.09, RAPID_OFF_S=.06, RAPID_RPM_DROP=250;
        public static double NECTAR_RAPID_PULSE_S=.10, NECTAR_RAPID_OFF_S=.07, NECTAR_RAPID_RPM_DROP=300;
        public static boolean FEED_END_EARLY=true; // end pulse when the next loop would overshoot more than this one undershoots
        // ---- preset (odometry-free) fallback: hold A, RT fires; 0 disables ----
        public static double PRESET_RPM=0, PRESET_HOOD_DEG=65;
        // ---- SOTM / solver ----
        public static double MARGIN=1; // extra aperture clearance, inches
        public static double MAX_POSE_AGE_S=.12; // reject stale odometry before feeding
        public static double MAX_LEAD=60, MAX_OMEGA=1.5, MAX_STATIC_SPEED=2, MAX_SPEED=60, LATERAL_TOL=1.5;
        public static double VELOCITY_DEADBAND=1, OMEGA_DEADBAND=.04, VELOCITY_FILTER_TAU=.035;
        public static double VELOCITY_JUMP=10, VELOCITY_JUMP_GAIN=.8, MOTION_MAX_DT=.2;
        public static boolean USE_ACCELERATION=false;
        public static double ACCEL_FILTER_TAU=.08, MAX_ACCEL=150, MAX_ALPHA=8;
        public static int ROOT_SCAN=48, HEADING_ITERS=30, BISECT_ITERS=35;
        public static double ROOT_TOL=.02, ROOT_ACCEPT_TOL=.03;
        public static boolean INCREMENTAL_SEARCH=true; // spread the outward grid over loops; paused while feeding
        public static double SOLVER_BUDGET_MS=2; // per-loop grid budget (incremental) or per-search cap (legacy); center/cached always solved
        public static double OPTIMIZER_HZ=15, GRID_STEP=1.5, SCORE_A=100, SCORE_B=80;
        public static int GRID_RADIUS=4;
        public static Interp TABLE_INTERP=Interp.PCHIP; public static int POLY_DEGREE=2; // applied when a profile is built
        // ---- vision tuning (checked only while a camera is enabled) ----
        public static double MAX_VISION_AGE=.25, VISION_HOLD=.45;
        public static double KALMAN_Q=.5, KALMAN_GATE=16.27, VISION_MAX_SIGMA=30;
        public static double CELL_CONSISTENCY=8, VISION_Z_MIN=45, VISION_Z_MAX=75, VISION_MAX_OMEGA=3;
        public static double VISION_MAX_OFFSET=18, TARGET_SLEW=35, CELL_CONFIRM_WINDOW=.35, DOWN_Z_MAX=90;
        public static int CELL_CONFIRM_FRAMES=2, VISION_SEED_FRAMES=2;
        public static double WEBCAM_SIGMA_BASE=1, WEBCAM_SIGMA_RANGE=.0005, LL_SIGMA_BASE=2, LL_SIGMA_RANGE=.0008;
        public static double CAMERA_MAX_RANGE=120, WEBCAM_UP_ROLL=70, WEBCAM_DOWN_ROLL=110;
        public static double LL_MAX_STALE_MS=150;
        // ---- calibration OpMode ----
        public static double CAL_RPM_STEP=100, CAL_RPM_FINE_STEP=25, CAL_HOOD_STEP=1;
    }

    // ===== Match snapshot: optional Panels edits only affect next START =====
    private static Alliance activeAlliance=ALLIANCE;
    private static boolean depthActive, outwardActive;
    private static HeadingController activeHeading=HeadingController.PEDRO;
    private static StartCell activeCell=StartCell.CAD_DEFAULT;
    public static StartCell startCell(){return activeCell;}
    public static Alliance alliance(){return activeAlliance;}
    public static boolean depth(){return depthActive||outwardActive;}
    public static boolean outward(){return outwardActive;}
    public static HeadingController headingController(){return activeHeading;}
    public static void latchMatch(){
        activeAlliance=ALLIANCE==null?Alliance.RED:ALLIANCE;
        activeHeading=HEADING_CONTROLLER==null?HeadingController.PEDRO:HEADING_CONTROLLER;
        activeCell=START_CELL==null?StartCell.CAD_DEFAULT:START_CELL;
        depthActive=ENABLE_DEPTH_MODEL;outwardActive=ENABLE_OUTWARD_OPTIMIZATION;
    }

    // ===== Validation, per subsystem. A disabled feature's settings are never checked,
    // and one subsystem's bad value never disables another. Fail closed, never NaN power. =====
    /** Field-centric driving and manual override; always needed. */
    public static boolean driveValid(){ return between(MANUAL_OVERRIDE,.05,1); }
    /** Only the latched controller's gains are checked. */
    public static boolean headingValid(){
        if(headingController()==HeadingController.PEDRO)return between(HEADING_STRENGTH,0,1);
        return between(HEAD_KP,0,20)&&between(HEAD_KI,0,20)&&between(HEAD_KD,0,10)&&between(HEAD_KF,0,1)&&between(HEAD_KV,0,10)
            &&between(HEAD_DEADBAND_DEG,0,10)&&between(HEAD_F_RAMP_DEG,.1,90)&&between(HEAD_MAX_POWER,.01,1)
            &&between(HEAD_SLEW,.1,100)&&between(HEAD_I_LIMIT,0,1)&&between(HEAD_RATE_TAU,.001,1)&&between(HEAD_SETTLE_RATE,0,1)
            &&(!HEAD_PREDICTIVE_BRAKE||between(HEADING_STRENGTH,0,1));
    }
    public static boolean motionValid(){
        return between(MAX_POSE_AGE_S,.02,.5)&&between(VELOCITY_DEADBAND,0,5)&&between(OMEGA_DEADBAND,0,.5)
            &&between(VELOCITY_FILTER_TAU,0,.5)&&between(VELOCITY_JUMP,0,100)&&between(VELOCITY_JUMP_GAIN,0,1)&&between(MOTION_MAX_DT,.02,1)
            &&(!USE_ACCELERATION||(between(ACCEL_FILTER_TAU,.001,1)&&between(MAX_ACCEL,0,400)&&between(MAX_ALPHA,0,30)));
    }
    public static boolean solverValid(){
        return between(RELEASE_DELAY,0,.5)&&between(MAX_LEAD,0,150)&&between(MAX_OMEGA,0,10)&&between(MAX_STATIC_SPEED,0,20)
            &&between(MAX_SPEED,0,150)&&between(LATERAL_TOL,.1,10)&&between(MARGIN,0,4)
            &&ROOT_SCAN>=8&&ROOT_SCAN<=96&&HEADING_ITERS>=5&&HEADING_ITERS<=100&&BISECT_ITERS>=5&&BISECT_ITERS<=60
            &&between(ROOT_TOL,.001,.5)&&between(ROOT_ACCEPT_TOL,ROOT_TOL,1)&&TABLE_INTERP!=null&&POLY_DEGREE>=1&&POLY_DEGREE<=3
            &&(!outward()||(between(SOLVER_BUDGET_MS,.5,40)&&between(OPTIMIZER_HZ,1,50)&&between(GRID_STEP,.25,4)
                &&GRID_RADIUS>=0&&GRID_RADIUS<=6&&between(SCORE_A,0,10000)&&between(SCORE_B,0,10000)));
    }
    /** Everything the auto-aim path needs (vision excluded: invalid vision degrades to odometry). */
    public static boolean aimValid(){ return driveValid()&&headingValid()&&motionValid()&&solverValid(); }
    /** Checked only while a camera is enabled. Invalid -> observations ignored, odometry targeting continues. */
    public static boolean visionValid(){
        return between(MAX_VISION_AGE,.01,.9)&&between(VISION_HOLD,0,2)&&between(KALMAN_Q,0,100)
            &&between(KALMAN_GATE,1,100)&&between(VISION_MAX_SIGMA,.1,100)&&between(CELL_CONSISTENCY,.1,30)
            &&between(VISION_Z_MIN,0,100)&&between(VISION_Z_MAX,VISION_Z_MIN,120)&&between(VISION_MAX_OMEGA,0,10)
            &&between(VISION_MAX_OFFSET,1,40)&&between(TARGET_SLEW,1,200)&&between(CELL_CONFIRM_WINDOW,.02,2)&&between(DOWN_Z_MAX,1,200)
            &&CELL_CONFIRM_FRAMES>=1&&CELL_CONFIRM_FRAMES<=10&&VISION_SEED_FRAMES>=1&&VISION_SEED_FRAMES<=10
            &&between(WEBCAM_SIGMA_BASE,.01,30)&&between(WEBCAM_SIGMA_RANGE,0,.01)
            &&between(LL_SIGMA_BASE,.01,30)&&between(LL_SIGMA_RANGE,0,.01)&&between(CAMERA_MAX_RANGE,1,200)
            &&between(WEBCAM_UP_ROLL,0,90)&&between(WEBCAM_DOWN_ROLL,90,180)&&between(LL_MAX_STALE_MS,1,900);
    }
    /** Flywheel, hood and feeder only. Aim/vision/heading edits can never stop the flywheel. */
    public static boolean launcherValid(){
        return Math.abs(FEED_DIRECTION)==1&&between(KP,0,1000)&&between(KI,0,1000)&&between(KD,0,1000)&&between(KF,0,1000)
            &&(!VOLTAGE_COMP_F||(between(NOMINAL_VOLTAGE,8,15)&&between(F_UPDATE_FRACTION,0,.5)))
            &&between(PRESPIN_RPM,0,MAX_RPM)&&(PRESPIN_RPM==0||PRESPIN_RPM>=MIN_RPM)&&between(INVALID_SPIN_HOLD,0,2)&&between(ABORT_SPIN_S,0,2)
            &&between(RPM_DEADBAND,0,Math.min(RPM_TOL,NECTAR_RPM_TOL))
            &&between(HOOD_SETTLE_S,0,3)&&between(HOOD_READY_TOL,.01,5)&&between(HOOD_DEADBAND,0,HOOD_READY_TOL)&&between(HOOD_SETTLE_STEP,.1,10)
            &&between(FEED_POWER,0,1)&&between(MIN_OFF_S,0,1)
            &&profileValid(FEED_PULSE_S,RECOVERY_S,READY_S,RPM_TOL)&&profileValid(NECTAR_FEED_PULSE_S,NECTAR_RECOVERY_S,NECTAR_READY_S,NECTAR_RPM_TOL)
            &&between(RAPID_PULSE_S,.01,2)&&between(RAPID_OFF_S,0,5)&&between(RAPID_RPM_DROP,0,MAX_RPM)
            &&between(NECTAR_RAPID_PULSE_S,.01,2)&&between(NECTAR_RAPID_OFF_S,0,5)&&between(NECTAR_RAPID_RPM_DROP,0,MAX_RPM)
            &&between(MANUAL_FEED_MIN_RPM,0,MAX_RPM)&&between(PRESET_RPM,0,MAX_RPM)&&(PRESET_RPM==0||(PRESET_RPM>=MIN_RPM&&between(PRESET_HOOD_DEG,HOOD_MIN,HOOD_MAX)));
    }
    private static boolean profileValid(double pulse,double recovery,double ready,double tol){
        return between(pulse,.01,2)&&between(recovery,0,5)&&between(ready,0,3)&&between(tol,1,MAX_RPM);
    }
    /** OpMode-level settings that are not owned by a subsystem. */
    public static boolean opModeValid(){ return between(TELEMETRY_HZ,0,100)&&VOLLEY_SIZE>=1&&VOLLEY_SIZE<=8; }
    /** Everything, for telemetry and backward compatibility. Do not use as an interlock. */
    public static boolean tuningValid(){
        return aimValid()&&visionValid()&&launcherValid()&&opModeValid()
            &&between(CAL_RPM_STEP,1,1000)&&between(CAL_RPM_FINE_STEP,1,1000)&&between(CAL_HOOD_STEP,.05,10);
    }
    static boolean between(double x,double a,double b){return Double.isFinite(x)&&x>=a&&x<=b;}
}
