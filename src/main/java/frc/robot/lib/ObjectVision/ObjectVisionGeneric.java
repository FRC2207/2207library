package frc.robot.lib.ObjectVision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Optional;

public class ObjectVisionGeneric extends SubsystemBase {
    /** The frame iSpy is currently publishing in. */
    public enum Frame {
        /** No tracker: x is forward, y is left, relative to the robot. */
        ROBOT_RELATIVE,
        /** Tracker enabled: x and y are already field coordinates. */
        FIELD_RELATIVE
    }

    /** One detection from the latest iSpy frame. */
    public record Detection(
            String className,
            double confidence,
            double x,
            double y,
            double z,
            double roll,
            double pitch,
            double yaw,
            String depthSource) {

        /** True when x and y are usable numbers. */
        public boolean hasFinitePosition() {
            return Double.isFinite(x) && Double.isFinite(y);
        }

        /** The detection position in iSpy's output units (metres with the FRC pack). */
        public Translation2d translation() {
            return new Translation2d(x, y);
        }

        /** The raw iSpy pose, without applying the robot pose. */
        public Pose3d toPose3d() {
            return new Pose3d(x, y, z, new Rotation3d(roll, pitch, yaw));
        }
    }

    private final ObjectVisionIO io;
    private final ObjectVisionIO.ObjectVisionIOInputs inputs = new ObjectVisionIO.ObjectVisionIOInputs();
    private final Frame frame;
    private final List<Detection> detections = new ArrayList<>();
    private final List<Detection> detectionsView = Collections.unmodifiableList(detections);

    /**
     * Creates a robot-relative reader, which is the default when no tracker is
     * enabled.
     */
    public ObjectVisionGeneric(ObjectVisionIO io) {
        this(io, Frame.ROBOT_RELATIVE);
    }

    /** Creates a reader for the frame iSpy is actually publishing. */
    public ObjectVisionGeneric(ObjectVisionIO io, Frame frame) {
        this.io = io;
        this.frame = frame;
    }

    @Override
    public void periodic() {
        update();
    }

    /** Reads the newest frame from iSpy and refreshes the detection list. */
    public void update() {
        io.updateInputs(inputs);
        rebuildDetections();
    }

    public Frame getFrame() {
        return frame;
    }

    public int getDetectionCount() {
        return detections.size();
    }

    public boolean hasDetection() {
        return !detections.isEmpty();
    }

    public boolean hasDetection(String className) {
        for (Detection detection : detections) {
            if (detection.className().equals(className)) {
                return true;
            }
        }
        return false;
    }

    /** All detections from the latest frame. The list is read-only. */
    public List<Detection> getDetections() {
        return detectionsView;
    }

    /** All detections whose class name matches exactly. */
    public List<Detection> getDetections(String className) {
        return detections.stream()
                .filter(detection -> detection.className().equals(className))
                .toList();
    }

    /** One detection by index, or empty when the index is out of range. */
    public Optional<Detection> getDetection(int index) {
        if (index < 0 || index >= detections.size()) {
            return Optional.empty();
        }
        return Optional.of(detections.get(index));
    }

    /** The detection with the highest confidence. */
    public Optional<Detection> getBestDetection() {
        return getBestDetection(null);
    }

    /** The highest-confidence detection with the given class name. */
    public Optional<Detection> getBestDetection(String className) {
        return detections.stream()
                .filter(Detection::hasFinitePosition)
                .filter(detection -> className == null || detection.className().equals(className))
                .max(Comparator.comparingDouble(Detection::confidence));
    }

    /** The detection closest to the robot's current field pose. */
    public Optional<Detection> getClosestDetection(Pose2d robotPose) {
        return getClosestDetection(robotPose, null);
    }

    /** The closest detection with the given class name. */
    public Optional<Detection> getClosestDetection(Pose2d robotPose, String className) {
        return detections.stream()
                .filter(Detection::hasFinitePosition)
                .filter(detection -> className == null || detection.className().equals(className))
                .min(Comparator.comparingDouble(
                        detection -> fieldDistance(detection, robotPose)));
    }

    /** Converts a detection index into the field frame. */
    public Optional<Pose3d> getFieldPose(int index, Pose2d robotPose) {
        return getDetection(index)
                .filter(Detection::hasFinitePosition)
                .map(detection -> toFieldPose(detection, robotPose));
    }

    /** Converts every detection into the field frame. */
    public List<Pose3d> getFieldPoses(Pose2d robotPose) {
        return detections.stream()
                .filter(Detection::hasFinitePosition)
                .map(detection -> toFieldPose(detection, robotPose))
                .toList();
    }

    /** The highest-confidence detection, converted to the field frame. */
    public Optional<Pose3d> getBestFieldPose(Pose2d robotPose) {
        return getBestDetection()
                .map(detection -> toFieldPose(detection, robotPose));
    }

    /**
     * The highest-confidence detection of a class, converted to the field frame.
     */
    public Optional<Pose3d> getBestFieldPose(Pose2d robotPose, String className) {
        return getBestDetection(className)
                .map(detection -> toFieldPose(detection, robotPose));
    }

    /** The closest detection, converted to the field frame. */
    public Optional<Pose3d> getClosestFieldPose(Pose2d robotPose) {
        return getClosestDetection(robotPose)
                .map(detection -> toFieldPose(detection, robotPose));
    }

    /** The closest detection of a class, converted to the field frame. */
    public Optional<Pose3d> getClosestFieldPose(Pose2d robotPose, String className) {
        return getClosestDetection(robotPose, className)
                .map(detection -> toFieldPose(detection, robotPose));
    }

    /**
     * Converts a detection into the field frame.
     *
     * <p>
     * For {@link Frame#FIELD_RELATIVE} this returns the raw iSpy pose. For
     * {@link Frame#ROBOT_RELATIVE} it rotates and translates the detection by the
     * supplied robot pose.
     */
    public Pose3d toFieldPose(Detection detection, Pose2d robotPose) {
        if (frame == Frame.FIELD_RELATIVE) {
            return detection.toPose3d();
        }

        Transform2d robotToDetection = new Transform2d(
                new Translation2d(detection.x(), detection.y()),
                new Rotation2d(detection.yaw()));
        Pose2d fieldPose = robotPose.transformBy(robotToDetection);

        return new Pose3d(
                fieldPose.getX(),
                fieldPose.getY(),
                detection.z(),
                new Rotation3d(
                        detection.roll(),
                        detection.pitch(),
                        fieldPose.getRotation().getRadians()));
    }

    private double fieldDistance(Detection detection, Pose2d robotPose) {
        return toFieldPose(detection, robotPose)
                .toPose2d()
                .getTranslation()
                .getDistance(robotPose.getTranslation());
    }

    private void rebuildDetections() {
        detections.clear();

        if (inputs.objectX == null || inputs.objectY == null) {
            return;
        }

        int count = Math.min(inputs.objectX.length, inputs.objectY.length);
        for (int i = 0; i < count; i++) {
            detections.add(new Detection(
                    stringAt(inputs.objectClassNames, i),
                    doubleAt(inputs.objectConfidence, i),
                    inputs.objectX[i],
                    inputs.objectY[i],
                    doubleAt(inputs.objectZ, i),
                    doubleAt(inputs.objectRoll, i),
                    doubleAt(inputs.objectPitch, i),
                    doubleAt(inputs.objectYaw, i),
                    stringAt(inputs.objectDepthSource, i)));
        }
    }

    private static double doubleAt(double[] values, int index) {
        return values != null && index < values.length ? values[index] : 0.0;
    }

    private static String stringAt(String[] values, int index) {
        return values != null && index < values.length ? values[index] : "";
    }
}
