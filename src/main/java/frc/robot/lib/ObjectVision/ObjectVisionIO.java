package frc.robot.lib.ObjectVision;

import org.littletonrobotics.junction.AutoLog;

public interface ObjectVisionIO {
    @AutoLog
    public static class ObjectVisionIOInputs {
        // Keep only the data the robot needs; iSpy publishes more than this.
        public double[] objectX = new double[]{};
        public double[] objectY = new double[]{};
        public double[] objectZ = new double[]{};
        public double[] objectPitch = new double[]{};
        public double[] objectYaw = new double[]{};
        public double[] objectRoll = new double[]{};
        public String[] objectClassNames = new String[]{};
        public double[] objectConfidence = new double[]{};
        public String[] objectDepthSource = new String[]{};
    }

    public default void updateInputs(ObjectVisionIOInputs inputs) {}
}