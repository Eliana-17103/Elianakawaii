package org.firstinspires.ftc.teamcode.balltrackingv1;

import static org.firstinspires.ftc.teamcode.balltrackingv1.TrackingConstants.*;

/** TrackingConstants are static and mutable; reset the ones tests rely on so test order doesn't matter. */
final class TestDefaults {
    private TestDefaults() {
    }

    static void apply() {
        TARGET_PIECE = GamePiece.POLLEN;
        CAMERA_MOUNT_HEADING_OFFSET = 180;
        CAMERA_HEIGHT_INCHES = 10;
        CAMERA_PITCH_DEGREES = -20;
        CAMERA_FORWARD_INCHES = -8;
        CAMERA_LEFT_INCHES = 0;
        CAMERA_HFOV_DEG = 54.5;
        CAMERA_VFOV_DEG = 42;
        MAX_TRACK_RANGE_IN = 90;
        MIN_DEPRESSION_DEG = 3;
        FOV_MARGIN_DEG = 4;
        ASSOCIATION_GATE_IN = 8;
        MEMORY_BLEND = 0.4;
        MIN_HITS = 2;
        MISS_REMOVE_S = 0.6;
        MAX_ATTEMPTS = 2;
        ROBOT_LENGTH_IN = 18;
        ROBOT_WIDTH_IN = 18;
        INTAKE_HEADING_OFFSET_DEG = 180;
        INTAKE_REACH_IN = 9;
        INTAKE_OVERDRIVE_IN = 3;
        FIELD_SIZE_IN = 144;
        WALL_CLEARANCE_IN = 1;
        NEAR_WALL_IN = 14;
        STAGE_DISTANCE_IN = 22;
        REACH_SLOP_IN = 3;
        USE_CURRENT = true;
        CURRENT_SPIKE_AMPS = 0.8;
        CURRENT_SPIKE_S = 0.06;
        CURRENT_IGNORE_S = 0.3;
        CURRENT_BASELINE_TAU_S = 0.4;
        POSSESSION_FALLBACK_S = 0.5;
    }
}
