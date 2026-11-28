package org.firstinspires.ftc.teamcode.aimv3;
/** All robot/field assumptions live here. No dummy calibration can enable firing. */
public final class RobotConfig {
    private RobotConfig(){}
    public enum Alliance {RED,BLUE}
    public enum Camera {OFF,WEBCAM,LIMELIGHT}
    public static final Alliance ALLIANCE=Alliance.RED;
    public static final Camera CAMERA=Camera.OFF;
    public static final String WEBCAM="thriftycam", LIMELIGHT="limelight", FLYWHEEL="flywheel", HOOD="hood", FEEDER="transfer";
    public static final int LL_PIPELINE=3;
    public static final boolean FIELD_VERIFIED=false, SHOOTER_VERIFIED=false, CAMERA_VERIFIED=false, FEEDER_VERIFIED=false;
    public static final boolean ENABLE_DEPTH_MODEL=false; // CAD model available; enable after testing center shots
    public static final boolean ENABLE_OUTWARD_OPTIMIZATION=false; // start center first
    public static final Vec START=new Vec(72,72,0); // x,y,heading; intentionally unconfirmed
    public static final boolean START_VERIFIED=false;
    public static final double FIELD_OFFSET_RAD=0, DRIVER_STRAFE_SIGN=1, DRIVER_TURN_SIGN=1;
    public static final double HEADING_STRENGTH=.5;
    public static final double PIVOT_AXIS_RAD=0; // verify in Pedro frame
    public static final boolean RED_LOW_AXIS=true, AUDIENCE_POSITIVE_ARM=false;
    public static final double HIVE_AXIS_OFFSET=25.5/2; // manual 9-10, not frame width/4
    public static final double OPENING_OUTWARD=16.4436; // CAD inner-rim polygon centroid
    public static final double OPENING_Z=58.3817; // CAD inner-rim polygon centroid, inches above tiles
    public static final double OPENING_PLANE_DEG=60; // STEP planar front-rib normal; NOT a projectile descent requirement
    public static final double DEPTH=12.0179, MARGIN=1; // STEP front rim to inner back skin; conservative extra clearance
    public static final double PIVOT_HEIGHT=43.9497;
    public static final double HIVE_CENTER_SHIFT=.00836; // STEP X offset of pair relative to tile center
    public static final double POLLEN_RADIUS=1.4, NECTAR_RADIUS=1.8;
    public static final Vec SHOOTER=new Vec(0,0,14); // forward,left,exit height; measure
    public static final double SHOOTER_YAW=0, RELEASE_DELAY=.10;
    public static final double TICKS_PER_FLYWHEEL_REV=28, MAX_RPM=6000, MIN_RPM=100;
    public static final double KP=0,KI=0,KD=0,KF=0; // enter actual tuned coefficients (TPS units)
    public static final double HOOD_MIN=40,HOOD_MAX=87;
    // Measure linkage: monotonically ordered physical hood degrees and matching servo positions.
    public static final double[] HOOD_MAP_DEG={}, HOOD_MAP_SERVO={};
    public static final double FIXED_HOOD_DEG=65; // measure fixed physical hood
    public static final boolean HOOD_FIXED_HARDWARE=false; // true if no servo
    public static final double RPM_TOL=60, READY_S=.12, HOOD_SETTLE_S=.25, FEED_POWER=-1, FEED_PULSE_S=.10, RECOVERY_S=.25;
    public static final double MAX_LEAD=60, MAX_OMEGA=1.5, MAX_STATIC_SPEED=2, MAX_SPEED=60, LATERAL_TOL=1.5;
    public static final double MAX_VISION_AGE=.25, VISION_HOLD=.45;
    public static final Vec CAMERA_OFFSET=new Vec(6,0,10); // robot frame; measure
    public static final double CAMERA_YAW=0,CAMERA_PITCH=0; // radians, positive up; mount with zero roll
    // Limelight: surveyed vector from each tag center to its own opening center when that cell is UP,
    // in Pedro WORLD axes, indexed id-30. Do NOT guess. Also measure acceptable up-tag Z range.
    public static final Vec[] LL_TAG_TO_OPENING=new Vec[16];
    public static final double LL_UP_TAG_Z_MIN=Double.NaN, LL_UP_TAG_Z_MAX=Double.NaN;
}
