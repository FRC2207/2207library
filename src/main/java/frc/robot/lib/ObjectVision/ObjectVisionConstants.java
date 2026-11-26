package frc.robot.lib.ObjectVision;

/** Tuning and timing values for {@link ObjectVision}. */
public final class ObjectVisionConstants {
    private ObjectVisionConstants() {
    }

    public static final int MAX_DETECTIONS = 300;

    // Drive to the remembered field point. The route is a straight line from
    // where the robot was when the button was pressed to the remembered ball.
    public static final double DRIVE_KP = 1.2;
    public static final double MAX_DRIVE_SPEED_MPS = 1.25;
    public static final double MIN_DRIVE_SPEED_MPS = 0.10;
    public static final double ARRIVAL_TOLERANCE_M = 0.05;
    public static final double DRIVE_TIMEOUT_S = 6.0;

    // Phase 1: rotate in place until the intake side points at the ball.
    // The pose heading is CCW-positive (GyroIONavX negates the NavX angle), so
    // the controller output is used with a POSITIVE sign. Using a negative
    // sign here is positive feedback and makes the robot rock back and forth.
    public static final double AIM_KP = 1.3;
    public static final double AIM_KD = 0.2;
    public static final double AIM_MAX_OMEGA_RAD_PER_SEC = 1.8;
    public static final double AIM_MAX_ACCEL_RAD_PER_SEC2 = 4.0;
    public static final double AIM_TOLERANCE_RAD = Math.toRadians(1.0);
    public static final double AIM_TOLERANCE_RAD_PER_SEC = Math.toRadians(10.0);
    // Measured robot angular velocity must also be small before the aim phase
    // is considered settled. Ending on heading error alone lets the drive start
    // while the robot is still rotating, which carries it past the target.
    public static final double AIM_SETTLE_OMEGA_RAD_PER_SEC = Math.toRadians(5.0);
    public static final double AIM_TIMEOUT_S = 5.0;

    // Heading hold used during the straight drive so the intake stays square to
    // the remembered ball instead of drifting as the robot moves.
    public static final double HEADING_KP = 2.5;
    public static final double HEADING_MAX_OMEGA_RAD_PER_SEC = 0.8;

    // The pivot has no public position getter, so lower it with a slow setpoint
    // ramp. This keeps the motion slow without touching Pivot.java.
    public static final double PIVOT_LOWER_TIME_S = 2.5;
    public static final double PIVOT_SETTLE_TIME_S = 0.4;
    public static final double PIVOT_FLIP_UP_PAUSE_S = 0.2;

    // After picking up a ball, raise the pivot and run the launcher briefly.
    public static final double LAUNCH_TIME_S = 2.0;
    public static final double BALL_SEQUENCE_TIMEOUT_S = 20.0;

    // Search behaviour for the one-shot complete routine.
    public static final double SEARCH_SPIN_OMEGA_RAD_PER_SEC = 1.5;
    public static final double SEARCH_TIMEOUT_S = 8.0;

    public static final double TEST_TARGET_FORWARD_M = 0.5;
}
