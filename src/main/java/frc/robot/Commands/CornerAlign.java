package frc.robot.Commands;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import dev.doglog.DogLog;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import frc.robot.Drivetrain.CTRESwerveDrivetrain;
import frc.robot.Vision.Vision;

/**
 * PhotonVision-assisted "drive to corner" alignment.
 *
 * <p>While active, reads the drivetrain's fused pose (Pigeon heading plus
 * PhotonVision AprilTag position) and applies a proportional field-relative
 * controller that drives the robot to a fixed room pose regardless of where it
 * started. The command finishes once the robot is within
 * {@link CornerAlignConstants#POSITION_TOLERANCE_METERS} of the target position
 * and {@link CornerAlignConstants#HEADING_TOLERANCE_RADIANS} of the target
 * heading.
 *
 * <p>Once vision has localized the robot, alignment may continue on the fused
 * drivetrain pose while the cameras are between tag views (for example after
 * reaching a corner that faces away from all tags). This lets the driver switch
 * directly from one corner to the other without backing up manually; live
 * PhotonVision estimates resume correcting the pose as soon as tags reappear.
 *
 * <p>The control law is pure and vendor-free ({@link #compute}); only
 * {@link #create} touches the drivetrain request types, so the math is
 * unit-tested without hardware.
 */
public final class CornerAlign {

    /**
     * Robot-centric velocity command for one control loop, plus the errors it
     * was computed from. {@code velocityX}/{@code velocityY} are in the robot
     * frame, matching {@link SwerveRequest.RobotCentric}.
     */
    public record Output(
            double velocityX,
            double velocityY,
            double omega,
            double distanceMeters,
            double headingErrorRadians,
            boolean atSetpoint) {}

    private CornerAlign() {}

    /**
     * Builds the alignment command for one fixed target pose.
     *
     * @param drivetrain the swerve drivetrain that owns the fused pose
     * @param vision used to require a live vision estimate before driving
     * @param target the room-frame pose to hold
     */
    public static Command create(CTRESwerveDrivetrain drivetrain, Vision vision, Pose2d target) {
        SwerveRequest.RobotCentric request = new SwerveRequest.RobotCentric()
                .withDriveRequestType(SwerveModule.DriveRequestType.Velocity);
        boolean[] waypointReached = {false};

        return Commands.run(() -> {
                    Pose2d current = drivetrain.getState().Pose;
                    Pose2d activeTarget = activeTarget(current, target, waypointReached);
                    Output output = compute(current, activeTarget);
                    if (!canDrive(vision, output)) {
                        drivetrain.setControl(new SwerveRequest.Idle());
                        return;
                    }
                    drivetrain.setControl(request
                            .withVelocityX(output.velocityX())
                            .withVelocityY(output.velocityY())
                            .withRotationalRate(output.omega()));
                    DogLog.log("CornerAlign/DistanceMeters", output.distanceMeters());
                    DogLog.log("CornerAlign/HeadingErrorRadians", output.headingErrorRadians());
                    DogLog.log("CornerAlign/AtSetpoint", output.atSetpoint());
                }, drivetrain)
                .beforeStarting(() -> waypointReached[0] = false)
                .until(() -> {
                    Pose2d current = drivetrain.getState().Pose;
                    Pose2d activeTarget = activeTarget(current, target, waypointReached);
                    Output output = compute(current, activeTarget);
                    return canDrive(vision, output) && output.atSetpoint();
                })
                .withName("CornerAlign");
    }

    /**
     * When crossing the room, first route to a staging point well away from the
     * tagged back wall, then approach the corner target. This keeps the rotating
     * chassis clear of the wall on ZR-to-ZL and ZL-to-ZR transitions.
     */
    private static Pose2d activeTarget(Pose2d current, Pose2d target, boolean[] waypointReached) {
        if (waypointReached[0]) {
            return target;
        }
        double distanceToTarget = current.getTranslation().getDistance(target.getTranslation());
        if (distanceToTarget <= CornerAlignConstants.TRANSIT_DISTANCE_METERS) {
            waypointReached[0] = true;
            return target;
        }
        double heading = target.getRotation().getRadians();
        double stagingX = target.getX()
                - Math.cos(heading) * CornerAlignConstants.STAGING_RUN_UP_METERS;
        double stagingY = target.getY()
                - Math.sin(heading) * CornerAlignConstants.STAGING_RUN_UP_METERS;
        Pose2d waypoint = new Pose2d(
                stagingX,
                stagingY,
                target.getRotation());
        if (current.getTranslation().getDistance(waypoint.getTranslation())
                <= CornerAlignConstants.WAYPOINT_REACHED_METERS) {
            waypointReached[0] = true;
            return target;
        }
        return waypoint;
    }

    /**
     * Driving is allowed while vision is live, or after the robot has localized
     * at least once and the fused drivetrain pose is available for dead reckoning.
     * Disabling vision explicitly still stops alignment.
     */
    private static boolean canDrive(Vision vision, Output output) {
        return vision.isEnabled()
                && (vision.isVisionActive() || vision.getLatestAcceptedPose().isPresent());
    }

    /** True when {@code current} is inside the position and heading tolerances for {@code target}. */
    public static boolean isAligned(Pose2d current, Pose2d target) {
        return compute(current, target).atSetpoint();
    }

    /**
     * Computes the robot-centric velocity command that drives {@code current} to
     * {@code target}.
     *
     * <p>A proportional term on the field-frame position error is rotated into
     * the robot frame so it can be applied with the robot-centric swerve request,
     * and a proportional term on the shortest-path heading error sets the
     * rotation rate. Linear speed magnitude and angular rate are clamped.
     */
    static Output compute(Pose2d current, Pose2d target) {
        double dx = target.getX() - current.getX();
        double dy = target.getY() - current.getY();
        double distance = Math.hypot(dx, dy);

        double headingError = normalizeAngle(
                target.getRotation().getRadians() - current.getRotation().getRadians());

        double velocityXField = CornerAlignConstants.TRANSLATION_KP * dx;
        double velocityYField = CornerAlignConstants.TRANSLATION_KP * dy;
        double fieldSpeed = Math.hypot(velocityXField, velocityYField);
        if (distance > CornerAlignConstants.POSITION_TOLERANCE_METERS
                && fieldSpeed < CornerAlignConstants.MIN_SPEED_METERS_PER_SECOND) {
            if (fieldSpeed > 1e-9) {
                double scale = CornerAlignConstants.MIN_SPEED_METERS_PER_SECOND / fieldSpeed;
                velocityXField *= scale;
                velocityYField *= scale;
            } else {
                velocityXField = CornerAlignConstants.MIN_SPEED_METERS_PER_SECOND;
                velocityYField = 0.0;
            }
        }
        if (fieldSpeed > CornerAlignConstants.MAX_SPEED_METERS_PER_SECOND) {
            double scale = CornerAlignConstants.MAX_SPEED_METERS_PER_SECOND / fieldSpeed;
            velocityXField *= scale;
            velocityYField *= scale;
        }

        double heading = current.getRotation().getRadians();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double velocityXRobot = velocityXField * cos + velocityYField * sin;
        double velocityYRobot = -velocityXField * sin + velocityYField * cos;

        double omega = CornerAlignConstants.HEADING_KP * headingError;
        if (Math.abs(headingError) > CornerAlignConstants.HEADING_TOLERANCE_RADIANS
                && Math.abs(omega) < CornerAlignConstants.MIN_OMEGA_RADIANS_PER_SECOND) {
            omega = Math.copySign(CornerAlignConstants.MIN_OMEGA_RADIANS_PER_SECOND, headingError);
        }
        omega = clamp(omega, CornerAlignConstants.MAX_OMEGA_RADIANS_PER_SECOND);

        boolean atSetpoint = distance <= CornerAlignConstants.POSITION_TOLERANCE_METERS
                && Math.abs(headingError) <= CornerAlignConstants.HEADING_TOLERANCE_RADIANS;
        if (atSetpoint) {
            velocityXRobot = 0.0;
            velocityYRobot = 0.0;
            omega = 0.0;
        }

        return new Output(
                velocityXRobot, velocityYRobot, omega, distance, headingError, atSetpoint);
    }

    /** Wraps an angle in radians to the shortest equivalent in [-pi, pi]. */
    static double normalizeAngle(double radians) {
        return Math.IEEEremainder(radians, 2.0 * Math.PI);
    }

    private static double clamp(double value, double limit) {
        return Math.max(-limit, Math.min(limit, value));
    }
}
