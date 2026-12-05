package frc.robot.lib.ObjectVision;

public final class ObjectVisionConstants {
    private ObjectVisionConstants() {
    }

    // "Global" constants
    public static final int MAX_DETECTIONS = 300;
    public static final boolean ISPY_FIELD_RELATIVE = false;
    public static final double VISION_STALE_TIMEOUT_S = 0.5;

    public static final double DRIVE_KP = 1.2;
    public static final double MAX_DRIVE_SPEED_MPS = 1.25;
    public static final double MIN_DRIVE_SPEED_MPS = 0.10;
    public static final double ARRIVAL_TOLERANCE_M = 0.05;
    public static final double DRIVE_TIMEOUT_S = 6.0;

    public static final double AIM_KP = 1.3;
    public static final double AIM_KD = 0.2;
    public static final double AIM_MAX_OMEGA_RAD_PER_SEC = 1.8;
    public static final double AIM_MAX_ACCEL_RAD_PER_SEC2 = 4.0;
    public static final double AIM_TOLERANCE_RAD = Math.toRadians(1.0);
    public static final double AIM_TOLERANCE_RAD_PER_SEC = Math.toRadians(10.0);
    public static final double AIM_SETTLE_OMEGA_RAD_PER_SEC = Math.toRadians(5.0);
    public static final double AIM_TIMEOUT_S = 5.0;

    public static final double HEADING_KP = 2.5;
    public static final double HEADING_MAX_OMEGA_RAD_PER_SEC = 0.8;

    public static final double PIVOT_LOWER_TIME_S = 2.5;
    public static final double PIVOT_SETTLE_TIME_S = 0.4;
    public static final double PIVOT_FLIP_UP_PAUSE_S = 0.2;

    public static final double LAUNCH_TIME_S = 2.0;
    public static final double BALL_SEQUENCE_TIMEOUT_S = 20.0;

    public static final double SEARCH_SPIN_OMEGA_RAD_PER_SEC = 1.5;
    public static final double SEARCH_TIMEOUT_S = 8.0;

    public static final double CLEANUP_SEARCH_TIMEOUT_S = 5.0;

    public static final double RANDOM_SHOT_MIN_DISTANCE_M = 3.0;
    public static final double RANDOM_SHOT_MAX_DISTANCE_M = 6.0;
    public static final double RANDOM_LOOP_RETRY_DELAY_S = 0.5;

    public static final double FOLLOW_STANDOFF_M = 1;
    public static final double FOLLOW_DISTANCE_DEADBAND_M = 0.02;
    public static final double FOLLOW_LATERAL_DEADBAND_M = 0.02;
    public static final double FOLLOW_TURN_KP = 2.0;
    public static final double FOLLOW_TURN_KD = 0.2;
    public static final double FOLLOW_MAX_OMEGA_RAD_PER_SEC = 1.2;
    public static final double FOLLOW_MAX_OMEGA_ACCEL_RAD_PER_SEC2 = 8.0;
    public static final double FOLLOW_DRIVE_KP = 1.0;
    public static final double FOLLOW_DRIVE_KD = 0.1;
    public static final double FOLLOW_MAX_SPEED_MPS = 0.9;
    public static final double FOLLOW_MAX_REVERSE_SPEED_MPS = 0.4;
    public static final double FOLLOW_MAX_DRIVE_ACCEL_MPS2 = 3.0;
    public static final double FOLLOW_TARGET_HOLD_S = 0.15;
    public static final double FOLLOW_SEARCH_SPIN_OMEGA_RAD_PER_SEC = 2.0 * Math.PI / 5.0;

    public static final double TEST_TARGET_FORWARD_M = 0.5;
}
