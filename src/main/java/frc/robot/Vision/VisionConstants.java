package frc.robot.Vision;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.system.Filesystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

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
     * Front camera mount, measured from robot center (26 in frame, so edges at
     * +/-13 in): 7 in forward (6 in behind the front edge), 1 in left (12 in across
     * from the front-left corner), 22 in up from the bellypan plus the 1 8/9 in
     * bellypan clearance = 23 8/9 in above the floor. Faces forward (yaw 0).
     */
    public static final Transform3d ROBOT_TO_FRONT = new Transform3d(
            new Translation3d(
                    UnitConversions.inchesToMeters(7.0),
                    UnitConversions.inchesToMeters(1.0),
                    UnitConversions.inchesToMeters(22.0 + 17.0 / 9.0)),
            new Rotation3d(0.0, 0.0, 0.0));

    /**
     * Back camera mount, measured from robot center: 5 in ahead of center (8 in
     * depth from the front edge, same reference as the front camera), 1.5 in right
     * (11.5 in across from the front-right corner), 23 8/9 in above the floor (22
     * from the bellypan plus the 1 8/9 in clearance). Faces backward, so yaw is
     * 180 deg.
     */
    public static final Transform3d ROBOT_TO_BACK = new Transform3d(
            new Translation3d(
                    UnitConversions.inchesToMeters(5.0),
                    UnitConversions.inchesToMeters(-1.5),
                    UnitConversions.inchesToMeters(22.0 + 17.0 / 9.0)),
            new Rotation3d(0.0, 0.0, Math.toRadians(180.0)));

    /**
     * Enabled: both cameras are mounted back-to-back on the single central
     * extrusion near the front of the robot, one facing forward and one facing
     * backward. Re-measure and re-confirm if the mount moves.
     */
    public static final boolean CAMERA_TRANSFORMS_CONFIGURED = true;

    /**
     * Practice-room layout toggle. Enabled for the room alignment exercise: the
     * pose estimator localizes against {@code deploy/room-field.json} (tags
     * 5, 7, 8, 12, 13) instead of the competition field.
     */
    public static final boolean USE_PRACTICE_ROOM = true;

    public static final Field FIELD_LAYOUT =
            Field.loadField(Fields.FRC_2026_REBUILT_ANDY_MARK);

    /** Tags 5, 7, 8, 12, 13 mounted around the practice room; see room-field.json. */
    public static final Field PRACTICE_ROOM_LAYOUT = loadPracticeRoom();

    private static Field loadPracticeRoom() {
        try {
            Path path = Filesystem.getDeployDirectory().toPath().resolve("room-field.json");
            if (Files.exists(path)) {
                return Field.loadFromFile(path);
            }
            DriverStationErrors.reportWarning("room-field.json not found in deploy; using the field layout", false);
        } catch (IOException e) {
            DriverStationErrors.reportError("Failed to load room-field.json: " + e.getMessage(), false);
        }
        return FIELD_LAYOUT;
    }

    /** The layout the estimator and pose filter should use. */
    public static Field activeFieldLayout() {
        return USE_PRACTICE_ROOM ? PRACTICE_ROOM_LAYOUT : FIELD_LAYOUT;
    }

    public static final double MAX_AMBIGUITY = 0.2;
    public static final double MAX_DISTANCE_METERS = 4.0;
    public static final double MAX_MEASUREMENT_AGE_SECONDS = 0.5;
    /** Reject coprocessor multi-tag solutions that do not fit the room layout. */
    public static final double MAX_MULTI_TAG_REPROJECTION_ERROR_PIXELS = 3.0;
    public static final double LINEAR_STD_DEV_BASELINE = 0.02;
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
