package frc.robot.lib.ObjectVision;

import static frc.robot.lib.ObjectVision.ObjectVisionConstants.*;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.current.Constants.PivotConstants;
import frc.robot.current.subsystems.Climber;
import frc.robot.current.subsystems.Intake;
import frc.robot.current.subsystems.Outtake;
import frc.robot.current.subsystems.Pivot;
import frc.robot.current.subsystems.swerveDrive.Drive;
import java.util.Optional;
import java.util.Set;

public class ObjectVision extends SubsystemBase {
        private final Drive swerve;
        private final ObjectVisionGeneric vision;

        private final Pose3d[] detectionsBuffer = new Pose3d[MAX_DETECTIONS];

        public ObjectVision(Drive drive, ObjectVisionIO io) {
                this.swerve = drive;
                this.vision = new ObjectVisionGeneric(
                                io, ObjectVisionGeneric.Frame.ROBOT_RELATIVE);

                for (int i = 0; i < MAX_DETECTIONS; i++) {
                        detectionsBuffer[i] = new Pose3d();
                }
        }

        @Override
        public void periodic() {
                vision.update();

                int logged = 0;
                Pose2d robotPose = swerve.getPose();
                for (ObjectVisionGeneric.Detection detection : vision.getDetections()) {
                        if (logged >= MAX_DETECTIONS) {
                                break;
                        }
                        if (!detection.hasFinitePosition()) {
                                continue;
                        }
                        // iSpy publishes robot-relative WPILib coords in metres IF USING FRC PACK!
                        // NOTE: This works ONLY IF USING FRC PACK!
                        Translation2d detectionField = fieldPoint(robotPose, detection.x(), detection.y());
                        detectionsBuffer[logged++] = new Pose3d(
                                        detectionField.getX(),
                                        detectionField.getY(),
                                        0.102,
                                        new Rotation3d());
                }
        }

        public boolean hasDetection(String className) {
                return vision.hasDetection(className);
        }

        public boolean hasDetection() {
                return vision.hasDetection();
        }

        private static Translation2d fieldPoint(Pose2d robotPose, double forward, double left) {
                Translation2d robotToDetection = new Translation2d(forward, left);
                return robotPose.transformBy(new Transform2d(robotToDetection, new Rotation2d())).getTranslation();
        }

        private Translation2d snapshotDetectionField() {
                Optional<ObjectVisionGeneric.Detection> detection = vision.getDetection(0);
                if (detection.isEmpty() || !detection.get().hasFinitePosition()) {
                        return null;
                }

                double forward = detection.get().x(); // WPILib +X: forward
                double left = detection.get().y(); // WPILib +Y: left

                return fieldPoint(swerve.getPose(), forward, left);
        }

        private Command lowerPivotSlowly(Pivot pivot) {
                if (!Pivot.isUp) {
                        // Already below the "up" threshold. There is nothing high left to
                        // lower slowly, so just finish the move and let it settle.
                        return Commands.sequence(
                                        Commands.runOnce(
                                                        () -> pivot.setPivotPosition(
                                                                        PivotConstants.collectionRotations),
                                                        pivot),
                                        Commands.waitSeconds(PIVOT_SETTLE_TIME_S));
                }

                double[] startTime = { Double.NaN };
                return Commands.run(
                                () -> {
                                        if (Double.isNaN(startTime[0])) {
                                                startTime[0] = Timer.getFPGATimestamp();
                                        }
                                        double t = MathUtil.clamp(
                                                        (Timer.getFPGATimestamp() - startTime[0]) / PIVOT_LOWER_TIME_S,
                                                        0.0, 1.0);
                                        double setpoint = PivotConstants.storedRotations
                                                        + (PivotConstants.collectionRotations
                                                                        - PivotConstants.storedRotations) * t;
                                        pivot.setPivotPosition(setpoint);
                                },
                                pivot)
                                // startTime is set on the first execute(), before isFinished() runs.
                                // A NaN start time compares false, so no extra guard is needed.
                                .until(() -> Timer.getFPGATimestamp() - startTime[0] >= PIVOT_LOWER_TIME_S)
                                .andThen(Commands.waitSeconds(PIVOT_SETTLE_TIME_S));
        }

        private Command lowerPivot(Pivot pivot) {
                return Commands.sequence(
                                lowerPivotSlowly(pivot),
                                Commands.either(
                                                Commands.sequence(
                                                                pivot.gotoCollectionPos(),
                                                                Commands.waitSeconds(PIVOT_SETTLE_TIME_S)),
                                                Commands.none(),
                                                () -> Pivot.isUp));
        }

        /**
         * After intake, flip the pivot up, pause briefly, then lower it slowly again.
         * This always ramps from the stored position, so it does not use the
         * {@link Pivot#isUp} shortcut in {@code lowerPivotSlowly}.
         */
        private Command flipUpThenLowerSlowly(Pivot pivot) {
                double[] startTime = { Double.NaN };
                return Commands.sequence(
                                pivot.gotoStoredPos()
                                                .beforeStarting(() -> Logger.recordOutput(
                                                                "ObjectVision/Status", "flipping intake up")),
                                Commands.waitSeconds(PIVOT_FLIP_UP_PAUSE_S),
                                Commands.run(
                                                () -> {
                                                        if (Double.isNaN(startTime[0])) {
                                                                startTime[0] = Timer.getFPGATimestamp();
                                                        }
                                                        double t = MathUtil.clamp(
                                                                        (Timer.getFPGATimestamp() - startTime[0]) / PIVOT_LOWER_TIME_S,
                                                                        0.0, 1.0);
                                                        double setpoint = PivotConstants.storedRotations
                                                                        + (PivotConstants.collectionRotations
                                                                                        - PivotConstants.storedRotations) * t;
                                                        pivot.setPivotPosition(setpoint);
                                                },
                                                pivot)
                                                .until(() -> Timer.getFPGATimestamp() - startTime[0] >= PIVOT_LOWER_TIME_S)
                                                .andThen(Commands.waitSeconds(PIVOT_SETTLE_TIME_S)));
        }

        private Command aimAt(Translation2d target) {
                return aimAt(target, 0.0);
        }

        /**
         * Rotates the robot so a target is lined up with a fixed offset from the
         * intake direction. A +90° offset points the shooter (90° right of the
         * intake) at the target.
         */
        private Command aimAt(Translation2d target, double headingOffsetRad) {
                ProfiledPIDController controller = new ProfiledPIDController(
                                AIM_KP,
                                0.0,
                                AIM_KD,
                                new TrapezoidProfile.Constraints(
                                                AIM_MAX_OMEGA_RAD_PER_SEC,
                                                AIM_MAX_ACCEL_RAD_PER_SEC2));
                controller.enableContinuousInput(-Math.PI, Math.PI);
                controller.setTolerance(AIM_TOLERANCE_RAD, AIM_TOLERANCE_RAD_PER_SEC);

                return Commands.run(
                                () -> {
                                        Pose2d pose = swerve.getPose();
                                        double desiredHeading = MathUtil.angleModulus(
                                                        headingTo(pose, target) + headingOffsetRad);
                                        double headingError = MathUtil.angleModulus(
                                                        desiredHeading - pose.getRotation().getRadians());

                                        // ProfiledPIDController already includes the profile
                                        // velocity in calculate(); adding it again makes the
                                        // turn overshoot.
                                        double omega = MathUtil.clamp(
                                                        controller.calculate(pose.getRotation().getRadians(),
                                                                        desiredHeading),
                                                        -AIM_MAX_OMEGA_RAD_PER_SEC,
                                                        AIM_MAX_OMEGA_RAD_PER_SEC);

                                        // Pure rotation in place; pose heading is robot-relative so
                                        // omega is used directly.
                                        swerve.runVelocity(new ChassisSpeeds(0.0, 0.0, omega));

                                        Logger.recordOutput("ObjectVision/AimErrorDeg", Math.toDegrees(headingError));
                                        Logger.recordOutput(
                                                        "ObjectVision/AimSetpointVelDegS",
                                                        Math.toDegrees(controller.getSetpoint().velocity));
                                        Logger.recordOutput(
                                                        "ObjectVision/AimMeasuredOmegaDegS",
                                                        Math.toDegrees(swerve
                                                                        .getChassisSpeeds().omegaRadiansPerSecond));
                                },
                                swerve)
                                .beforeStarting(() -> {
                                        controller.reset(swerve.getPose().getRotation().getRadians());
                                        Logger.recordOutput(
                                                        "ObjectVision/Status",
                                                        headingOffsetRad == 0.0
                                                                        ? "aiming at locked ball"
                                                                        : "aiming shooter at target");
                                })
                                .until(() -> {
                                        Pose2d pose = swerve.getPose();
                                        double desiredHeading = MathUtil.angleModulus(
                                                        headingTo(pose, target) + headingOffsetRad);
                                        double headingError = MathUtil.angleModulus(
                                                        desiredHeading - pose.getRotation().getRadians());
                                        double measuredOmega = swerve.getChassisSpeeds().omegaRadiansPerSecond;
                                        return Math.abs(headingError) <= AIM_TOLERANCE_RAD
                                                        && Math.abs(measuredOmega) <= AIM_SETTLE_OMEGA_RAD_PER_SEC
                                                        && Math.abs(controller
                                                                        .getSetpoint().velocity) <= AIM_TOLERANCE_RAD_PER_SEC;
                                })
                                .withTimeout(AIM_TIMEOUT_S)
                                .finallyDo(interrupted -> swerve.stop());
        }

        private static double headingTo(Pose2d pose, Translation2d target) {
                Translation2d delta = target.minus(pose.getTranslation());
                return Math.atan2(delta.getY(), delta.getX());
        }

        private Command driveTo(Translation2d target) {
                return Commands.run(
                                () -> {
                                        Pose2d pose = swerve.getPose();

                                        Translation2d delta = target.minus(pose.getTranslation());
                                        double distance = delta.getNorm();

                                        double speed = MathUtil.clamp(
                                                        DRIVE_KP * distance,
                                                        0.0,
                                                        MAX_DRIVE_SPEED_MPS);

                                        if (distance <= ARRIVAL_TOLERANCE_M) {
                                                speed = 0.0;
                                        } else if (speed < MIN_DRIVE_SPEED_MPS) {
                                                speed = MIN_DRIVE_SPEED_MPS;
                                        }

                                        // Calculate velocity in the FIELD coordinate frame.
                                        double vxField = distance > 0.0
                                                        ? (delta.getX() / distance) * speed
                                                        : 0.0;

                                        double vyField = distance > 0.0
                                                        ? (delta.getY() / distance) * speed
                                                        : 0.0;

                                        // Convert field-relative velocity into robot-relative velocity.
                                        ChassisSpeeds robotRelative = ChassisSpeeds.fromFieldRelativeSpeeds(
                                                        vxField,
                                                        vyField,
                                                        0.0,
                                                        pose.getRotation());

                                        // No rotational velocity: preserve the robot's heading.
                                        swerve.runVelocity(robotRelative);

                                        Logger.recordOutput("ObjectVision/DriveToDistanceM", distance);
                                        Logger.recordOutput("ObjectVision/DriveToSpeedMPS", speed);
                                        Logger.recordOutput("ObjectVision/DriveToFieldVX", vxField);
                                        Logger.recordOutput("ObjectVision/DriveToFieldVY", vyField);
                                },
                                swerve)
                                .beforeStarting(() -> {
                                        Logger.recordOutput(
                                                        "ObjectVision/Status",
                                                        "driving directly to ball without aiming");
                                })
                                .until(() -> swerve.getPose()
                                                .getTranslation()
                                                .getDistance(target) <= ARRIVAL_TOLERANCE_M)
                                .withTimeout(DRIVE_TIMEOUT_S)
                                .finallyDo(interrupted -> swerve.stop());
        }

        private Command driveStraightTo(Translation2d target) {
                // Captured at command start so the heading is held for the whole drive.
                final double[] lockedHeading = { 0.0 };
                return Commands.run(
                                () -> {
                                        Pose2d pose = swerve.getPose();
                                        double centerDistance = pose.getTranslation().getDistance(target);

                                        double speed = MathUtil.clamp(
                                                        DRIVE_KP * centerDistance, 0.0, MAX_DRIVE_SPEED_MPS);
                                        if (centerDistance <= ARRIVAL_TOLERANCE_M) {
                                                speed = 0.0;
                                        } else if (speed < MIN_DRIVE_SPEED_MPS) {
                                                speed = MIN_DRIVE_SPEED_MPS;
                                        }

                                        // Hold the heading so the robot drives straight at the ball.
                                        double headingError = MathUtil.angleModulus(
                                                        lockedHeading[0] - pose.getRotation().getRadians());
                                        double omega = MathUtil.clamp(
                                                        HEADING_KP * headingError,
                                                        -HEADING_MAX_OMEGA_RAD_PER_SEC,
                                                        HEADING_MAX_OMEGA_RAD_PER_SEC);

                                        swerve.runVelocity(new ChassisSpeeds(speed, 0.0, omega));

                                        Logger.recordOutput("ObjectVision/RemainingM", centerDistance);
                                        Logger.recordOutput(
                                                        "ObjectVision/DriveHeadingErrorDeg",
                                                        Math.toDegrees(headingError));
                                },
                                swerve)
                                .beforeStarting(() -> {
                                        Pose2d pose = swerve.getPose();
                                        lockedHeading[0] = Math.atan2(
                                                        target.getY() - pose.getTranslation().getY(),
                                                        target.getX() - pose.getTranslation().getX());
                                        Logger.recordOutput(
                                                        "ObjectVision/LockedDriveHeadingDeg",
                                                        Math.toDegrees(lockedHeading[0]));
                                        Logger.recordOutput(
                                                        "ObjectVision/Status", "driving to ball center");
                                })
                                .until(() -> swerve.getPose().getTranslation()
                                                .getDistance(target) <= ARRIVAL_TOLERANCE_M)
                                .withTimeout(DRIVE_TIMEOUT_S)
                                .finallyDo(interrupted -> swerve.stop());
        }

        private Command launchThenRaise(Pivot pivot, Outtake outtake) {
                // Keep the intake/pivot down through the feed and the shot. It only
                // flips back up once the ball has been launched.
                return Commands.sequence(
                                outtake.timedLaunch(LAUNCH_TIME_S)
                                                .beforeStarting(() -> Logger.recordOutput(
                                                                "ObjectVision/Status", "launching ball")),
                                outtake.stop(),
                                pivot.gotoStoredPos()
                                                .beforeStarting(() -> Logger.recordOutput(
                                                                "ObjectVision/Status", "raising pivot after shot")),
                                Commands.waitSeconds(PIVOT_SETTLE_TIME_S));
        }

        public Command continuousObjectFollow(Pivot pivot, Intake intake, Outtake outtake) {
                return Commands.none();
        }

        public Command driveToObjectAndPoint(
                        Pivot pivot, Intake intake, Outtake outtake) {

                return Commands.defer(
                                () -> {
                                        Translation2d lockedBall = snapshotDetectionField();
                                        return Commands.sequence(
                                                        lowerPivot(pivot),
                                                        intake.intakeFast(),
                                                        aimAt(lockedBall),
                                                        driveStraightTo(lockedBall),
                                                        intake.stop().withTimeout(0.1).andThen(flipUpThenLowerSlowly(pivot)),
                                                        outtake.feedBall()
                                                                .beforeStarting(() -> Logger.recordOutput(
                                                                                "ObjectVision/Status", "feeding ball into hopper")),
                                                        launchThenRaise(pivot, outtake))
                                                        .finallyDo(interrupted -> swerve.stop())
                                                        .withTimeout(BALL_SEQUENCE_TIMEOUT_S);
                                },
                                Set.of(swerve, pivot, intake, outtake));
        }

        public Command driveToObject(
                        Pivot pivot, Intake intake, Outtake outtake) {
                return Commands.defer(
                                () -> {
                                        Translation2d lockedBall = snapshotDetectionField();
                                        return Commands.sequence(
                                                        lowerPivot(pivot),
                                                        intake.intakeFast(),
                                                        driveStraightTo(lockedBall),
                                                        intake.stop().withTimeout(0.1).andThen(flipUpThenLowerSlowly(pivot)),
                                                        outtake.feedBall()
                                                                        .beforeStarting(() -> Logger.recordOutput(
                                                                                        "ObjectVision/Status", "feeding ball into hopper")),
                                                        launchThenRaise(pivot, outtake))
                                                        .finallyDo(interrupted -> swerve.stop())
                                                        .withTimeout(BALL_SEQUENCE_TIMEOUT_S);
                                },
                                Set.of(swerve, pivot, intake, outtake));
        }

        /**
         * One-shot routine: spin in place until a ball is visible (unless one is
         * visible immediately), then drive to it, pick it up, feed it and launch.
         * The pickup sequence is copied inline so the target is captured AFTER the
         * search finishes rather than when the command is constructed.
         */
        public Command completeRun(Pivot pivot, Intake intake, Outtake outtake) {
                return Commands.defer(
                                () -> {
                                        if (!Climber.isWithinFrame()) {
                                                Logger.recordOutput(
                                                                "ObjectVision/Status",
                                                                "climber not stowed; pivot cannot lower");
                                                return Commands.none();
                                        }

                                        Pose2d startPose = swerve.getPose();
                                        Logger.recordOutput("ObjectVision/StartPose", startPose);

                                        Command search = snapshotDetectionField() == null
                                                        ? Commands.run(
                                                                        () -> swerve.runVelocity(new ChassisSpeeds(
                                                                                        0.0, 0.0, SEARCH_SPIN_OMEGA_RAD_PER_SEC)),
                                                                        swerve)
                                                                        .until(() -> snapshotDetectionField() != null)
                                                                        .finallyDo(interrupted -> swerve.stop())
                                                                        .withTimeout(SEARCH_TIMEOUT_S)
                                                        : Commands.none();

                                        return Commands.sequence(
                                                        search,
                                                        Commands.defer(
                                                                        () -> {
                                                                                Translation2d lockedBall = snapshotDetectionField();
                                                                                if (lockedBall == null) {
                                                                                        Logger.recordOutput(
                                                                                                        "ObjectVision/Status",
                                                                                                        "no ball in view");
                                                                                        return Commands.none();
                                                                                }

                                                                                Logger.recordOutput(
                                                                                                "ObjectVision/LockedBall",
                                                                                                new Pose2d(lockedBall, Rotation2d.kZero));
                                                                                Logger.recordOutput(
                                                                                                "ObjectVision/Status",
                                                                                                "ball locked");

                                                                                return Commands.sequence(
                                                                                                lowerPivot(pivot)
                                                                                                                .beforeStarting(() -> Logger.recordOutput(
                                                                                                                                "ObjectVision/Status", "lowering pivot")),
                                                                                                intake.intakeFast(),
                                                                                                aimAt(lockedBall),
                                                                                                driveStraightTo(lockedBall),
                                                                                                intake.stop().withTimeout(0.1).andThen(flipUpThenLowerSlowly(pivot)),
                                                                                                // Shooter is 90° right of the intake, so add +90° to
                                                                                // the robot heading needed to point at the start pose.
                                                                                aimAt(startPose.getTranslation(), Math.PI / 2.0),
                                                        outtake.feedBall()
                                                                        .beforeStarting(() -> Logger.recordOutput(
                                                                                        "ObjectVision/Status", "feeding ball into hopper")),
                                                                                launchThenRaise(pivot, outtake));
                                                                        },
                                                                        Set.of(swerve, pivot, intake, outtake)))
                                                        .finallyDo(interrupted -> swerve.stop())
                                                        .withTimeout(SEARCH_TIMEOUT_S + BALL_SEQUENCE_TIMEOUT_S);
                                },
                                Set.of(swerve, pivot, intake, outtake));
        }
}
