package frc.robot.current.subsystems.swerveDrive;

import static frc.robot.current.subsystems.swerveDrive.DriveConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;

/** Software steering loop with CANcoder angles in radians and duty-cycle output. */
final class CANcoderTurnController {
  private final PIDController controller = new PIDController(turnKp, turnKi, turnKd);

  CANcoderTurnController() {
    controller.enableContinuousInput(-Math.PI, Math.PI);
  }

  double calculate(double measuredAngle, double targetAngle, boolean feedbackValid) {
    if (!feedbackValid || !Double.isFinite(measuredAngle) || !Double.isFinite(targetAngle)) {
      reset();
      return 0.0;
    }
    double error = MathUtil.angleModulus(targetAngle - measuredAngle);
    if (Math.abs(error) <= turnPositionToleranceRad) {
      reset();
      return 0.0;
    }
    return MathUtil.clamp(controller.calculate(measuredAngle, targetAngle), -1.0, 1.0);
  }

  void reset() {
    controller.reset();
  }
}
