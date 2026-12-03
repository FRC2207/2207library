package frc.robot.lib.ObjectVision;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.networktables.TimestampedString;
import edu.wpi.first.wpilibj.Timer;

public class ObjectVisionIODetection implements ObjectVisionIO {

    private static final ObjectMapper MAPPER = new ObjectMapper();

    private static final double[] EMPTY_DOUBLE = new double[0];
    private static final String[] EMPTY_STRING = new String[0];

    private final NetworkTable table =
            NetworkTableInstance.getDefault().getTable("VisionData");

    private final StringSubscriber visionSub =
            table.getStringTopic("vision_data").subscribe("[]");

    private long lastMessageTimestamp = 0;
    private double lastMessageChangeSeconds = 0.0;

    @Override
    public void updateInputs(ObjectVisionIOInputs inputs) {
        TimestampedString timed = visionSub.getAtomic();

        if (timed.timestamp != lastMessageTimestamp) {
            lastMessageTimestamp = timed.timestamp;
            lastMessageChangeSeconds = Timer.getFPGATimestamp();
        }
        inputs.secondsSinceLastMessage = lastMessageChangeSeconds == 0.0
                ? Double.POSITIVE_INFINITY
                : Timer.getFPGATimestamp() - lastMessageChangeSeconds;

        JsonNode root = null;
        try {
            root = MAPPER.readTree(timed.value != null ? timed.value : "[]");
        } catch (Exception ignored) {
            // bad JSON
        }

        if (root == null || !root.isArray() || root.size() == 0) {
            clear(inputs);
            return;
        }

        int n = root.size();

        double[] x = new double[n];
        double[] y = new double[n];
        double[] z = new double[n];
        double[] roll = new double[n];
        double[] pitch = new double[n];
        double[] yaw = new double[n];
        String[] classNames = new String[n];
        double[] confidence = new double[n];
        String[] depthSource = new String[n];

        for (int i = 0; i < n; i++) {
            JsonNode d = root.get(i);

            x[i] = d.path("x").asDouble(0.0);
            y[i] = d.path("y").asDouble(0.0);
            z[i] = d.path("z").asDouble(0.0);
            roll[i] = d.path("roll").asDouble(0.0);
            pitch[i] = d.path("pitch").asDouble(0.0);
            yaw[i] = d.path("yaw").asDouble(0.0);
            classNames[i] = d.path("name").asText("");
            confidence[i] = d.path("confidence").asDouble(0.0);
            depthSource[i] = d.path("depth_source").asText("");
        }

        inputs.objectX = x;
        inputs.objectY = y;
        inputs.objectZ = z;
        inputs.objectRoll = roll;
        inputs.objectPitch = pitch;
        inputs.objectYaw = yaw;
        inputs.objectClassNames = classNames;
        inputs.objectConfidence = confidence;
        inputs.objectDepthSource = depthSource;
    }

    private static void clear(ObjectVisionIOInputs inputs) {
        inputs.objectX = EMPTY_DOUBLE;
        inputs.objectY = EMPTY_DOUBLE;
        inputs.objectZ = EMPTY_DOUBLE;
        inputs.objectRoll = EMPTY_DOUBLE;
        inputs.objectPitch = EMPTY_DOUBLE;
        inputs.objectYaw = EMPTY_DOUBLE;
        inputs.objectClassNames = EMPTY_STRING;
        inputs.objectConfidence = EMPTY_DOUBLE;
        inputs.objectDepthSource = EMPTY_STRING;
    }
}