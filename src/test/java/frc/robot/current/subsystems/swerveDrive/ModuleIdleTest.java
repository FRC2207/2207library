package frc.robot.current.subsystems.swerveDrive;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class ModuleIdleTest {
  @BeforeAll
  static void initializeHal() {
    assertTrue(HAL.initialize(500, 0));
  }

  @Test
  void neutralExplicitlyClearsPreviousDriveOutputAndRetainsSteering() {
    RecordingIO io = new RecordingIO();
    Module module = new Module(io, 0);
    module.runSetpoint(new SwerveModuleState(1.0, Rotation2d.kZero));
    assertTrue(io.velocityControl);

    module.runSetpoint(new SwerveModuleState(0.0, Rotation2d.fromDegrees(30)));
    assertFalse(io.velocityControl, "Neutral must leave velocity control");
    assertEquals(0.0, io.voltage);
    assertEquals(30.0, io.turnTarget.getDegrees(), 1e-9);
  }

  @Test
  void normalForwardReverseAndOptimizedSteeringRemainAvailable() {
    RecordingIO io = new RecordingIO();
    Module module = new Module(io, 0);
    for (double speed : new double[] {0.001, 1.0, -1.0}) {
      module.runSetpoint(new SwerveModuleState(speed, Rotation2d.kZero));
      assertTrue(io.velocityControl);
      assertEquals(speed / DriveConstants.wheelRadiusMeters, io.velocity, 1e-9);
    }
    module.runSetpoint(new SwerveModuleState(1.0, Rotation2d.fromDegrees(180)));
    assertTrue(io.velocityControl);
    assertEquals(-1.0 / DriveConstants.wheelRadiusMeters, io.velocity, 1e-9);
    assertEquals(0.0, io.turnTarget.getRadians(), 1e-9);

    module.runCharacterization(2.0);
    assertFalse(io.velocityControl);
    assertEquals(2.0, io.voltage);
    assertEquals(0.0, io.turnTarget.getRadians(), 1e-9);
  }

  @Test
  void simulatedNeutralAppliesZeroVoltsWhileWheelIsStillCoasting() {
    ModuleIOSim io = new ModuleIOSim();
    Module module = new Module(io, 0);
    ModuleIO.ModuleIOInputs inputs = new ModuleIO.ModuleIOInputs();
    module.runSetpoint(new SwerveModuleState(1.0, Rotation2d.kZero));
    for (int i = 0; i < 25; i++) {
      io.updateInputs(inputs);
    }
    assertTrue(Math.abs(inputs.driveVelocityRadPerSec) > 0.1);
    module.runSetpoint(new SwerveModuleState(0.0, Rotation2d.kZero));
    for (int i = 0; i < 25; i++) {
      io.updateInputs(inputs);
      assertEquals(0.0, inputs.driveAppliedVolts, "Neutral must not hunt wheel speed");
    }
    module.runSetpoint(new SwerveModuleState(-1.0, Rotation2d.kZero));
    io.updateInputs(inputs);
    assertTrue(inputs.driveAppliedVolts < 0.0, "Driving must resume after neutral");
  }

  private static class RecordingIO implements ModuleIO {
    boolean velocityControl;
    double voltage;
    double velocity;
    Rotation2d turnTarget;

    @Override
    public void setDriveOpenLoop(double output) {
      velocityControl = false;
      voltage = output;
    }

    @Override
    public void setDriveVelocity(double value) {
      velocityControl = true;
      velocity = value;
    }

    @Override
    public void setTurnPosition(Rotation2d value) {
      turnTarget = value;
    }
  }
}
