package frc.robot.Commands;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Fixed practice-room corner alignment poses and the go-to-pose tuning.
 *
 * <p>Room frame (see {@code deploy/room-field.json}): origin at the X=0 / Y=0
 * corner, +X along the 165 in (4.191 m) wall, +Y along the 135 in (3.429 m)
 * wall, heading CCW positive from +X. Each target is the midpoint of an
 * AprilTag pair and faces the corner the robot is aligned toward. Poses are
 * expressed in the room frame shared by the PhotonVision field layout and the
 * fused drivetrain pose.
 */
public final class CornerAlignConstants {
    private CornerAlignConstants() {}

    /**
     * Tag 13/tag 5 corner pose, backed 0.2 m out from the exact midpoint so the
     * chassis keeps wall clearance: x=0.7017 m, y=2.6102 m, heading=+130.6 deg.
     * Bound to the left trigger (ZL).
     */
    public static final Pose2d LEFT_CORNER_POSE =
            new Pose2d(0.7017, 2.6102, Rotation2d.fromDegrees(130.6));

    /**
     * Tag 8/tag 12 corner pose, backed 0.2 m out from the exact midpoint so the
     * chassis keeps wall clearance: x=3.4893 m, y=2.6102 m, heading=+49.4 deg.
     * Bound to the right trigger (ZR).
     */
    public static final Pose2d RIGHT_CORNER_POSE =
            new Pose2d(3.4893, 2.6102, Rotation2d.fromDegrees(49.4));

    /** Position error at which alignment counts as done, in meters. */
    public static final double POSITION_TOLERANCE_METERS = 0.05;

    /** Heading error at which alignment counts as done, in radians (2 deg). */
    public static final double HEADING_TOLERANCE_RADIANS = Math.toRadians(2.0);

    /** Proportional gain: commanded linear speed per meter of position error, in 1/s. */
    public static final double TRANSLATION_KP = 2.0;

    /** Proportional gain: commanded angular rate per radian of heading error, in 1/s. */
    public static final double HEADING_KP = 2.5;

    /** Linear speed clamp (magnitude), in meters per second. */
    public static final double MAX_SPEED_METERS_PER_SECOND = 0.8;

    /** Minimum creep speed outside tolerance to overcome drive static friction. */
    public static final double MIN_SPEED_METERS_PER_SECOND = 0.2;

    /** Angular rate clamp, in radians per second. */
    public static final double MAX_OMEGA_RADIANS_PER_SECOND = 2.0;

    /** Minimum turn rate outside heading tolerance to settle the final angle. */
    public static final double MIN_OMEGA_RADIANS_PER_SECOND = 0.25;

    /**
     * Run-up distance behind the corner pose along its heading. The robot first
     * drives out here, re-localizes on the tags, and then drives straight in.
     */
    public static final double STAGING_RUN_UP_METERS = 2.0;

    /** If the target is farther than this, travel via the staging row first. */
    public static final double TRANSIT_DISTANCE_METERS = 1.2;

    /** Distance from the staging point that counts as reaching the waypoint. */
    public static final double WAYPOINT_REACHED_METERS = 0.15;
}
