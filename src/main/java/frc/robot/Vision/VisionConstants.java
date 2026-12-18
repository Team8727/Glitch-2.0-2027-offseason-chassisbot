package frc.robot.Vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;

/**
 * Robot-specific vision configuration.
 *
 * <p>Camera transforms are TODO until the RubikPi mounts are measured on the
 * 2027 robot. Real-robot fusion is intentionally disabled until
 * {@link #CAMERA_TRANSFORMS_CONFIGURED} is flipped to true.
 */
public final class VisionConstants {
    private VisionConstants() {}

    /** PhotonVision camera names; these must match the names on the coprocessor exactly. */
    public static final String FRONT_CAMERA = "Front-CB";
    public static final String BACK_CAMERA = "Back-CB";

    /**
     * TODO: measure the front camera mount relative to robot center. The front
     * camera faces forward, toward the front-left/front-right swerve modules, so
     * its yaw is 0. Placeholder is 0.30 m forward, centered, 0.71 m up, level.
     */
    public static final Transform3d ROBOT_TO_FRONT = new Transform3d(
            new Translation3d(0.30, 0.0, 0.71),
            new Rotation3d(0.0, 0.0, 0.0));

    /**
     * TODO: measure the back camera mount relative to robot center. The back
     * camera faces backward, toward the back-left/back-right swerve modules, so
     * it is rotated 180 deg about Z. Placeholder is 0.30 m behind center,
     * centered, 0.71 m up.
     */
    public static final Transform3d ROBOT_TO_BACK = new Transform3d(
            new Translation3d(-0.30, 0.0, 0.71),
            new Rotation3d(0.0, 0.0, Math.toRadians(180.0)));

    /** Flip to true only after both transforms above are measured. */
    public static final boolean CAMERA_TRANSFORMS_CONFIGURED = false;

    public static final AprilTagFieldLayout FIELD_LAYOUT =
            AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);

    public static final double MAX_AMBIGUITY = 0.2;
    public static final double MAX_DISTANCE_METERS = 4.0;
    public static final double MAX_MEASUREMENT_AGE_SECONDS = 0.5;
    public static final double LINEAR_STD_DEV_BASELINE = 0.10;
    public static final double MIN_LINEAR_STD_DEV = 0.05;
    public static final double FIELD_MARGIN_METERS = 1.0;
    public static final double MAX_POSE_Z_METERS = 0.5;

    public static final int SIM_WIDTH = 1280;
    public static final int SIM_HEIGHT = 720;
    public static final double SIM_FOV_DEG = 70.0;
    public static final int SIM_FPS = 30;
    public static final double SIM_AVG_LATENCY_MS = 35.0;
    public static final double SIM_LATENCY_STD_DEV_MS = 5.0;
}
