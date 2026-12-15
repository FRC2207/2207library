// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.current.subsystems.swerveDrive;

import static frc.robot.current.subsystems.swerveDrive.DriveConstants.*;
import static frc.robot.lib.util.SparkUtil.*;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.Queue;
import java.util.function.DoubleSupplier;
import java.util.Arrays;

/**
 * Module IO implementation for SPARK MAX controllers and CANcoder steering feedback.
 */
public class ModuleIOSpark implements ModuleIO {
  private final Rotation2d zeroRotation;

  // Hardware objects
  private final SparkBase driveSpark;
  private final SparkBase turnSpark;
  private final RelativeEncoder driveEncoder;
  private final RelativeEncoder turnEncoder;
  private boolean turnEncoderInitialized;
  private boolean usingMotorEncoder;
  private final CANcoder customEncoder;
  private final StatusSignal<Angle> turnPosition;
  private final StatusSignal<AngularVelocity> turnVelocity;
  private static final double MAX_ENCODER_AGE_SECONDS = 0.1;
  // Closed loop controllers
  private final SparkClosedLoopController driveController;
  private final CANcoderTurnController turnController = new CANcoderTurnController();
  private Rotation2d turnSetpoint;

  // Queue inputs from odometry thread
  private final Queue<Double> timestampQueue;
  private final Queue<Double> drivePositionQueue;
  private final Queue<Double> turnPositionQueue;
  // Connection debouncers
  private final Debouncer driveConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer turnConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  // Reusable small buffers to avoid repeated allocations (max queue capacity is small)
  private final double[] timestampBuf = new double[20];
  private final double[] drivePosBuf = new double[20];
  private final Rotation2d[] turnPosBuf = new Rotation2d[20];

  public ModuleIOSpark(int module) {
    zeroRotation =
        switch (module) {
          case 0 -> frontLeftZeroRotation;
          case 1 -> frontRightZeroRotation;
          case 2 -> backLeftZeroRotation;
          case 3 -> backRightZeroRotation;
          default -> Rotation2d.kZero;
        };
    driveSpark =
        new SparkMax(
            switch (module) {
              case 0 -> frontLeftDriveCanId;
              case 1 -> frontRightDriveCanId;
              case 2 -> backLeftDriveCanId;
              case 3 -> backRightDriveCanId;
              default -> 0;
            },
            MotorType.kBrushless);
    turnSpark =
        new SparkMax(
            switch (module) {
              case 0 -> frontLeftTurnCanId;
              case 1 -> frontRightTurnCanId;
              case 2 -> backLeftTurnCanId;
              case 3 -> backRightTurnCanId;
              default -> 0;
            },
            MotorType.kBrushless);
    customEncoder =
        new CANcoder(
            switch (module) {
              case 0 -> frontLeftTurnEncoderCanId;
              case 1 -> frontRightTurnEncoderCanId;
              case 2 -> backLeftTurnEncoderCanId;
              case 3 -> backRightTurnEncoderCanId;
              default -> 0;
            });
    driveEncoder = driveSpark.getEncoder();
    turnEncoder = turnSpark.getEncoder();
    turnPosition = customEncoder.getAbsolutePosition();
    turnVelocity = customEncoder.getVelocity();
    BaseStatusSignal.setUpdateFrequencyForAll(odometryFrequency, turnPosition, turnVelocity);
    driveController = driveSpark.getClosedLoopController();

    // Configure drive motor
    var driveConfig = new SparkMaxConfig();
    driveConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(driveMotorCurrentLimit)
        .voltageCompensation(12.0);
    driveConfig
        .encoder
        .positionConversionFactor(driveEncoderPositionFactor)
        .velocityConversionFactor(driveEncoderVelocityFactor)
        .uvwMeasurementPeriod(10)
        .uvwAverageDepth(2);
    driveConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(driveKp, 0.0, driveKd);
    driveConfig
        .signals
        .primaryEncoderPositionAlwaysOn(true)
        .primaryEncoderPositionPeriodMs((int) (1000.0 / odometryFrequency))
        .primaryEncoderVelocityAlwaysOn(true)
        .primaryEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    tryUntilOk(
        driveSpark,
        5,
        () ->
            driveSpark.configure(
                driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
    tryUntilOk(driveSpark, 5, () -> driveEncoder.setPosition(0.0));

    // Configure turn motor
    var turnConfig = new SparkMaxConfig();
    turnConfig
        .inverted(turnInverted)
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(turnMotorCurrentLimit)
        .voltageCompensation(12.0);
    turnConfig
        .encoder
        .positionConversionFactor(turnEncoderPositionFactor)
        .velocityConversionFactor(turnEncoderVelocityFactor)
        .uvwAverageDepth(2);
    turnConfig
        .signals
        .primaryEncoderPositionAlwaysOn(true)
        .primaryEncoderPositionPeriodMs((int) (1000.0 / odometryFrequency))
        .primaryEncoderVelocityAlwaysOn(true)
        .primaryEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    tryUntilOk(
        turnSpark,
        5,
        () ->
            turnSpark.configure(
                turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
    turnPosition.waitForUpdate(MAX_ENCODER_AGE_SECONDS);
    initializeTurnEncoder();
    // Create odometry queues
    timestampQueue = SparkOdometryThread.getInstance().makeTimestampQueue();
    drivePositionQueue =
        SparkOdometryThread.getInstance().registerSignal(driveSpark, driveEncoder::getPosition);
    // A separate signal cache avoids sharing mutable Phoenix status data with the odometry thread.
    var odometryTurnPosition = turnPosition.clone();
    turnPositionQueue =
        SparkOdometryThread.getInstance().registerSignal(() -> {
          odometryTurnPosition.refresh();
          return readTurnPosition(odometryTurnPosition);
        });
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    // Update drive inputs
    sparkStickyFault = false;
    ifOk(driveSpark, driveEncoder::getPosition, (value) -> inputs.drivePositionRad = value);
    ifOk(driveSpark, driveEncoder::getVelocity, (value) -> inputs.driveVelocityRadPerSec = value);
    ifOk(
        driveSpark,
        new DoubleSupplier[] {driveSpark::getAppliedOutput, driveSpark::getBusVoltage},
        (values) -> inputs.driveAppliedVolts = values[0] * values[1]);
    ifOk(driveSpark, driveSpark::getOutputCurrent, (value) -> inputs.driveCurrentAmps = value);
    inputs.driveConnected = driveConnectedDebounce.calculate(!sparkStickyFault);

    // Update turn inputs
    sparkStickyFault = false;
    BaseStatusSignal.refreshAll(turnPosition, turnVelocity);
    initializeTurnEncoder();
    boolean cancoderValid = isPositionValid(turnPosition);
    double measuredAngle = readTurnPosition(turnPosition);
    boolean encoderValid = Double.isFinite(measuredAngle);
    boolean useMotorEncoder = !cancoderValid && encoderValid;
    if (useMotorEncoder != usingMotorEncoder) {
      turnController.reset();
    }
    usingMotorEncoder = useMotorEncoder;
    inputs.turnUsingMotorEncoder = usingMotorEncoder;
    inputs.turnCANcoderConnected = cancoderValid;
    if (encoderValid) {
      inputs.turnPosition = new Rotation2d(measuredAngle).minus(zeroRotation);
    } else {
      turnController.reset();
      turnSpark.setVoltage(0.0);
    }
    inputs.turnVelocityRadPerSec = 0.0;
    if (usingMotorEncoder) {
      ifOk(turnSpark, turnEncoder::getVelocity, value -> inputs.turnVelocityRadPerSec = value);
    } else if (cancoderValid && turnVelocity.getStatus().isOK()
        && turnVelocity.getTimestamp().getLatency() <= MAX_ENCODER_AGE_SECONDS) {
      inputs.turnVelocityRadPerSec = turnVelocity.getValueAsDouble() * 2.0 * Math.PI;
    }
    ifOk(
        turnSpark,
        new DoubleSupplier[] {turnSpark::getAppliedOutput, turnSpark::getBusVoltage},
        (values) -> inputs.turnAppliedVolts = values[0] * values[1]);
    ifOk(turnSpark, turnSpark::getOutputCurrent, (value) -> inputs.turnCurrentAmps = value);
    if (sparkStickyFault) {
      turnEncoderInitialized = false;
    }
    inputs.turnConnected = turnConnectedDebounce.calculate(!sparkStickyFault && encoderValid);
    if (turnSetpoint != null) {
      // Run once per robot cycle, including while holding the last requested angle.
      double targetAngle = turnSetpoint.plus(zeroRotation).getRadians();
      // Existing gains are duty cycle per radian, with 12 V SPARK voltage compensation.
      turnSpark.set(turnController.calculate(measuredAngle, targetAngle, encoderValid));
    }

    // Update odometry inputs
    // Drain timestampQueue into timestampBuf (avoid stream + lambda)
    int tIdx = 0;
    Double d;
    while ((d = timestampQueue.poll()) != null && tIdx < timestampBuf.length) {
      timestampBuf[tIdx++] = d.doubleValue();
    }
    inputs.odometryTimestamps = Arrays.copyOf(timestampBuf, tIdx);

    // Drain drivePositionQueue into primitive buffer and convert to double[] (radians)
    int pIdx = 0;
    while ((d = drivePositionQueue.poll()) != null && pIdx < drivePosBuf.length) {
      drivePosBuf[pIdx++] = d.doubleValue();
    }
    inputs.odometryDrivePositionsRad = Arrays.copyOf(drivePosBuf, pIdx);

    // Drain turnPositionQueue and convert to Rotation2d[] (avoid stream)
    int rIdx = 0;
    while ((d = turnPositionQueue.poll()) != null && rIdx < turnPosBuf.length) {
      // create Rotation2d minus zeroRotation - unavoidable allocation of Rotation2d here,
      // but removed stream/lambda overhead
      turnPosBuf[rIdx++] = new Rotation2d(d.doubleValue()).minus(zeroRotation);
    }
    inputs.odometryTurnPositions = Arrays.copyOf(turnPosBuf, rIdx);

    timestampQueue.clear();
    drivePositionQueue.clear();
    turnPositionQueue.clear();
  }

  @Override
  public void setDriveOpenLoop(double output) {
    driveSpark.setVoltage(output);
  }

  @Override
  public void setTurnOpenLoop(double output) {
    turnSetpoint = null;
    turnController.reset();
    turnSpark.setVoltage(output);
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    double ffVolts = driveKs * Math.signum(velocityRadPerSec) + driveKv * velocityRadPerSec;
    driveController.setSetpoint(
        velocityRadPerSec,
        ControlType.kVelocity,
        ClosedLoopSlot.kSlot0,
        ffVolts,
        ArbFFUnits.kVoltage);
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    turnSetpoint = rotation;
  }

  private static boolean isPositionValid(StatusSignal<Angle> position) {
    return position.getStatus().isOK()
        && position.getTimestamp().getLatency() <= MAX_ENCODER_AGE_SECONDS
        && Double.isFinite(position.getValueAsDouble());
  }

  private void initializeTurnEncoder() {
    checkTurnEncoderReference();
    if (turnEncoderInitialized || !isPositionValid(turnPosition)) {
      return;
    }
    // Retry on subsequent cycles if CANcoder or SPARK was unavailable during startup.
    double absoluteRadians = turnPosition.getValueAsDouble() * 2.0 * Math.PI;
    if (turnEncoder.setPosition(absoluteRadians) == REVLibError.kOk) {
      // Acknowledge the reset only after restoring the relative encoder reference.
      turnEncoderInitialized = turnSpark.clearFaults() == REVLibError.kOk;
    }
  }

  private void checkTurnEncoderReference() {
    var warnings = turnSpark.getStickyWarnings();
    if (turnSpark.getLastError() != REVLibError.kOk || warnings.hasReset) {
      turnEncoderInitialized = false;
    }
  }

  private double readTurnPosition(StatusSignal<Angle> absolutePosition) {
    if (isPositionValid(absolutePosition)) {
      return absolutePosition.getValueAsDouble() * 2.0 * Math.PI;
    }
    checkTurnEncoderReference();
    if (!turnEncoderInitialized) {
      return Double.NaN;
    }
    double motorPosition = turnEncoder.getPosition();
    if (turnSpark.getLastError() != REVLibError.kOk || !Double.isFinite(motorPosition)) {
      // A lost SPARK may have rebooted and lost the relative encoder reference.
      turnEncoderInitialized = false;
      return Double.NaN;
    }
    return motorPosition;
  }
}
