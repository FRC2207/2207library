package frc.robot.lib.ObjectVision;

import static frc.robot.lib.ObjectVision.ObjectVisionConstants.*;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.current.Constants.PivotConstants;
import frc.robot.current.subsystems.Climber;
import frc.robot.current.subsystems.Intake;
import frc.robot.current.subsystems.Outtake;
import frc.robot.current.subsystems.Pivot;
import frc.robot.current.subsystems.swerveDrive.Drive;
import java.util.Arrays;
import java.util.Optional;
import java.util.Random;
import java.util.Set;

public class ObjectVision extends SubsystemBase {
        private final Drive swerve;
        private final ObjectVisionGeneric vision;
        private final Random random = new Random();

        private final Pose2d[] detectionsBuffer = new Pose2d[MAX_DETECTIONS];

        public ObjectVision(Drive drive, ObjectVisionIO io) {
                this(drive, io, ISPY_FIELD_RELATIVE
                                ? ObjectVisionGeneric.Frame.FIELD_RELATIVE
                                : ObjectVisionGeneric.Frame.ROBOT_RELATIVE);
        }

        public ObjectVision(Drive drive, ObjectVisionIO io, ObjectVisionGeneric.Frame frame) {
                this.swerve = drive;
                this.vision = new ObjectVisionGeneric(io, frame);

                for (int i = 0; i < MAX_DETECTIONS; i++) {
                        detectionsBuffer[i] = new Pose2d();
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
                        Pose2d ballField = vision.toFieldPose(detection, robotPose).toPose2d();
                        detectionsBuffer[logged++] = new Pose2d(ballField.getTranslation(), Rotation2d.kZero);
                }

                Logger.recordOutput("ObjectVision/Detections", Arrays.copyOf(detectionsBuffer, logged));
        }

        public boolean hasDetection(String className) {
                return visionIsFresh() && vision.hasDetection(className);
        }

        public boolean hasDetection() {
                return visionIsFresh() && vision.hasDetection();
        }

        private boolean visionIsFresh() {
                return vision.getSecondsSinceLastMessage() <= VISION_STALE_TIMEOUT_S;
        }

        private Translation2d snapshotDetectionField() {
                if (!visionIsFresh()) {
                        return null;
                }

                Optional<Pose3d> detection = vision.getFieldPose(0, swerve.getPose());
                if (detection.isEmpty()) {
                        return null;
                }

                return detection.get().toPose2d().getTranslation();
        }

        private Translation2d closestDetectionField() {
                if (!visionIsFresh()) {
                        return null;
                }

                Optional<Pose3d> detection = vision.getClosestFieldPose(swerve.getPose());
                if (detection.isEmpty()) {
                        return null;
                }

                return detection.get().toPose2d().getTranslation();
        }

        private Command lowerPivotSlowly(Pivot pivot) {
                if (!Pivot.isUp) {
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

        private Command flipUpThenLowerSlowly(Pivot pivot) {
                double[] startTime = { Double.NaN };
                return Commands.sequence(
                                pivot.gotoStoredPos(),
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

                                        double omega = MathUtil.clamp(
                                                        controller.calculate(pose.getRotation().getRadians(),
                                                                        desiredHeading),
                                                        -AIM_MAX_OMEGA_RAD_PER_SEC,
                                                        AIM_MAX_OMEGA_RAD_PER_SEC);

                                        swerve.runVelocity(new ChassisSpeeds(0.0, 0.0, omega));
                                },
                                swerve)
                                .beforeStarting(() -> controller.reset(swerve.getPose().getRotation().getRadians()))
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
                                },
                                swerve)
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
                                },
                                swerve)
                                .beforeStarting(() -> {
                                        Pose2d pose = swerve.getPose();
                                        lockedHeading[0] = Math.atan2(
                                                        target.getY() - pose.getTranslation().getY(),
                                                        target.getX() - pose.getTranslation().getX());
                                })
                                .until(() -> swerve.getPose().getTranslation()
                                                .getDistance(target) <= ARRIVAL_TOLERANCE_M)
                                .withTimeout(DRIVE_TIMEOUT_S)
                                .finallyDo(interrupted -> swerve.stop());
        }

        private Command launchThenRaise(Pivot pivot, Outtake outtake) {
                return Commands.sequence(
                                outtake.timedLaunch(LAUNCH_TIME_S),
                                outtake.stop(),
                                pivot.gotoStoredPos(),
                                Commands.waitSeconds(PIVOT_SETTLE_TIME_S));
        }

        public Command continousObjectFollowCenter() {
                SlewRateLimiter vxLimiter = new SlewRateLimiter(FOLLOW_MAX_DRIVE_ACCEL_MPS2);
                SlewRateLimiter vyLimiter = new SlewRateLimiter(FOLLOW_MAX_DRIVE_ACCEL_MPS2);
                SlewRateLimiter omegaLimiter = new SlewRateLimiter(FOLLOW_MAX_OMEGA_ACCEL_RAD_PER_SEC2);

                Translation2d[] heldTarget = { null };
                double[] heldTargetTime = { Double.NEGATIVE_INFINITY };

                return Commands.run(
                                () -> {
                                        Pose2d robotPose = swerve.getPose();
                                        double now = Timer.getFPGATimestamp();

                                        Optional<Pose3d> targetField = visionIsFresh()
                                                        ? vision.getBestFieldPose(robotPose)
                                                        : Optional.empty();

                                        if (targetField.isPresent()) {
                                                heldTarget[0] = targetField.get().toPose2d().getTranslation();
                                                heldTargetTime[0] = now;
                                        } else if (heldTarget[0] == null
                                                        || now - heldTargetTime[0] > FOLLOW_TARGET_HOLD_S) {
                                                heldTarget[0] = null;
                                                double vx = vxLimiter.calculate(0.0);
                                                double vy = vyLimiter.calculate(0.0);
                                                double omega = omegaLimiter.calculate(
                                                                FOLLOW_SEARCH_SPIN_OMEGA_RAD_PER_SEC);
                                                swerve.runVelocity(new ChassisSpeeds(vx, vy, omega));
                                                return;
                                        }

                                        Pose2d targetRelative = new Pose2d(heldTarget[0], Rotation2d.kZero)
                                                        .relativeTo(robotPose);
                                        double forward = targetRelative.getX();
                                        double left = targetRelative.getY();
                                        double distance = Math.hypot(forward, left);

                                        // Small deadbands remove sensor buzz without the old
                                        // 17 cm snap when the ball crossed the edge.
                                        double lateralError = Math.abs(left) <= FOLLOW_LATERAL_DEADBAND_M
                                                        ? 0.0
                                                        : left;
                                        double centeringAngleRad = Math.atan2(
                                                        lateralError * Math.signum(forward), Math.abs(forward));

                                        // Damping on the measured rotation and closing speed
                                        // keeps the faster P gains from oscillating.
                                        ChassisSpeeds measured = swerve.getChassisSpeeds();
                                        double desiredOmega = MathUtil.clamp(
                                                        FOLLOW_TURN_KP * centeringAngleRad
                                                                        - FOLLOW_TURN_KD * measured.omegaRadiansPerSecond,
                                                        -FOLLOW_MAX_OMEGA_RAD_PER_SEC,
                                                        FOLLOW_MAX_OMEGA_RAD_PER_SEC);

                                        double distanceError = distance - FOLLOW_STANDOFF_M;
                                        if (Math.abs(distanceError) <= FOLLOW_DISTANCE_DEADBAND_M) {
                                                distanceError = 0.0;
                                        }

                                        double ux = distance > 0.0 ? forward / distance : 1.0;
                                        double uy = distance > 0.0 ? left / distance : 0.0;
                                        double closingSpeed = measured.vxMetersPerSecond * ux
                                                        + measured.vyMetersPerSecond * uy;
                                        double desiredSpeed = MathUtil.clamp(
                                                        FOLLOW_DRIVE_KP * distanceError
                                                                        - FOLLOW_DRIVE_KD * closingSpeed,
                                                        -FOLLOW_MAX_REVERSE_SPEED_MPS,
                                                        FOLLOW_MAX_SPEED_MPS);

                                        // Slew limit every output so a dropped frame, a target
                                        // switch, or the search spin cannot jerk the drivetrain.
                                        double vx = vxLimiter.calculate(desiredSpeed * ux);
                                        double vy = vyLimiter.calculate(desiredSpeed * uy);
                                        double omega = omegaLimiter.calculate(desiredOmega);

                                        swerve.runVelocity(new ChassisSpeeds(vx, vy, omega));
                                },
                                swerve)
                                .beforeStarting(() -> {
                                        heldTarget[0] = null;
                                        heldTargetTime[0] = Double.NEGATIVE_INFINITY;

                                        ChassisSpeeds measured = swerve.getChassisSpeeds();
                                        vxLimiter.reset(measured.vxMetersPerSecond);
                                        vyLimiter.reset(measured.vyMetersPerSecond);
                                        omegaLimiter.reset(measured.omegaRadiansPerSecond);
                                })
                                .finallyDo(interrupted -> swerve.stop());
        }

        public Command randomShotLoop(Pivot pivot, Intake intake, Outtake outtake) {
                return Commands.defer(
                                () -> {
                                        if (!Climber.isWithinFrame()) {
                                                return Commands.waitSeconds(RANDOM_LOOP_RETRY_DELAY_S);
                                        }

                                        Pose2d startPose = swerve.getPose();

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
                                                                                        return Commands.waitSeconds(
                                                                                                        RANDOM_LOOP_RETRY_DELAY_S);
                                                                                }

                                                                                double angle = random.nextDouble() * 2.0 * Math.PI;
                                                                                double range = RANDOM_SHOT_MIN_DISTANCE_M
                                                                                                + random.nextDouble()
                                                                                                                * (RANDOM_SHOT_MAX_DISTANCE_M
                                                                                                                                - RANDOM_SHOT_MIN_DISTANCE_M);
                                                                                Translation2d randomTarget = startPose
                                                                                                .getTranslation()
                                                                                                .plus(new Translation2d(
                                                                                                                range, new Rotation2d(angle)));

                                                                                return Commands.sequence(
                                                                                                lowerPivot(pivot),
                                                                                                intake.intakeFast(),
                                                                                                aimAt(lockedBall),
                                                                                                driveStraightTo(lockedBall),
                                                                                                intake.stop().withTimeout(0.1).andThen(flipUpThenLowerSlowly(pivot)),
                                                                                                aimAt(randomTarget, Math.PI / 2.0),
                                                                                                outtake.feedBall(),
                                                                                                launchThenRaise(pivot, outtake));
                                                                        },
                                                                        Set.of(swerve, pivot, intake, outtake)))
                                                        .finallyDo(interrupted -> {
                                                                swerve.stop();
                                                                if (interrupted) {
                                                                        // Cancelled mid run, so stop hopper and intake
                                                                        CommandScheduler.getInstance()
                                                                                        .schedule(intake.stop().withTimeout(0.1));
                                                                        CommandScheduler.getInstance().schedule(outtake.stop());
                                                                }
                                                        })
                                                        .withTimeout(SEARCH_TIMEOUT_S + BALL_SEQUENCE_TIMEOUT_S);
                                },
                                Set.of(swerve, pivot, intake, outtake))
                                .repeatedly();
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
                                                        outtake.feedBall(),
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
                                                        outtake.feedBall(),
                                                        launchThenRaise(pivot, outtake))
                                                        .finallyDo(interrupted -> swerve.stop())
                                                        .withTimeout(BALL_SEQUENCE_TIMEOUT_S);
                                },
                                Set.of(swerve, pivot, intake, outtake));
        }

        private Command pickUpBall(Translation2d ball) {
                return Commands.sequence(
                                aimAt(ball),
                                driveStraightTo(ball));
        }

        public Command cleanupFloor(Pivot pivot, Intake intake) {
                return Commands.defer(
                                () -> {
                                        if (!Climber.isWithinFrame()) {
                                                return Commands.none();
                                        }

                                        boolean[] noBallsLeft = { false };

                                        Command nextBall = Commands.defer(
                                                        () -> {
                                                                Translation2d ball = closestDetectionField();
                                                                if (ball != null) {
                                                                        return pickUpBall(ball);
                                                                }

                                                                return Commands.run(
                                                                                () -> swerve.runVelocity(
                                                                                                new ChassisSpeeds(
                                                                                                                0.0,
                                                                                                                0.0,
                                                                                                                SEARCH_SPIN_OMEGA_RAD_PER_SEC)),
                                                                                swerve)
                                                                                .until(() -> closestDetectionField() != null)
                                                                                .withTimeout(CLEANUP_SEARCH_TIMEOUT_S)
                                                                                .finallyDo(interrupted -> swerve.stop())
                                                                                .andThen(Commands.defer(
                                                                                                () -> {
                                                                                                        Translation2d found = closestDetectionField();
                                                                                                        if (found == null) {
                                                                                                                noBallsLeft[0] = true;
                                                                                                                return Commands.none();
                                                                                                        }
                                                                                                        return pickUpBall(found);
                                                                                                },
                                                                                                Set.of(swerve)));
                                                        },
                                                        Set.of(swerve));

                                        return Commands.sequence(
                                                        lowerPivot(pivot),
                                                        intake.intakeFast(),
                                                        nextBall
                                                                        .repeatedly()
                                                                        .until(() -> noBallsLeft[0]),
                                                        intake.stop().withTimeout(0.1))
                                                        .finallyDo(interrupted -> {
                                                                swerve.stop();
                                                                if (interrupted) {
                                                                        CommandScheduler.getInstance()
                                                                                        .schedule(intake.stop()
                                                                                                                                        .withTimeout(0.1));
                                                                }
                                                        });
                                },
                                Set.of(swerve, pivot, intake));
        }

        public Command completeRun(Pivot pivot, Intake intake, Outtake outtake) {
                return Commands.defer(
                                () -> {
                                        if (!Climber.isWithinFrame()) {
                                                return Commands.none();
                                        }

                                        Pose2d startPose = swerve.getPose();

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
                                                                                        return Commands.none();
                                                                                }

                                                                                return Commands.sequence(
                                                                                                lowerPivot(pivot),
                                                                                                intake.intakeFast(),
                                                                                                aimAt(lockedBall),
                                                                                                driveStraightTo(lockedBall),
                                                                                                intake.stop().withTimeout(0.1).andThen(flipUpThenLowerSlowly(pivot)),
                                                                                                aimAt(startPose.getTranslation(), Math.PI / 2.0),
                                                                                                outtake.feedBall(),
                                                                                                launchThenRaise(pivot, outtake));
                                                                        },
                                                                        Set.of(swerve, pivot, intake, outtake)))
                                                        .finallyDo(interrupted -> swerve.stop())
                                                        .withTimeout(SEARCH_TIMEOUT_S + BALL_SEQUENCE_TIMEOUT_S);
                                },
                                Set.of(swerve, pivot, intake, outtake));
        }
}
