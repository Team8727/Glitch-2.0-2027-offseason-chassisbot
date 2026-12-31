package frc.robot.Drivetrain;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

/**
 * Hardware-free snapshot of the swerve drivetrain for one control loop.
 *
 * <p>This is the only drivetrain value the logic layer needs. It carries plain
 * WPILib types, so commands, telemetry, and tests can reason about the drivetrain
 * without touching a TalonFX or a CANcoder. {@link DrivetrainIO} produces one of
 * these per loop; {@link CTRESwerveDrivetrain} fills it from the CTRE state.
 *
 * <p>The module-state arrays are copied in and out so a caller cannot mutate the
 * drivetrain's live state through this record.
 */
public record DrivetrainInputs(
        Pose2d pose,
        ChassisVelocities speeds,
        SwerveModuleVelocity[] moduleStates,
        SwerveModuleVelocity[] moduleTargets,
        Rotation2d operatorForwardDirection,
        double odometryPeriodSeconds) {

    public DrivetrainInputs {
        moduleStates = moduleStates == null ? new SwerveModuleVelocity[0] : moduleStates.clone();
        moduleTargets = moduleTargets == null ? new SwerveModuleVelocity[0] : moduleTargets.clone();
    }

    @Override
    public SwerveModuleVelocity[] moduleStates() {
        return moduleStates.clone();
    }

    @Override
    public SwerveModuleVelocity[] moduleTargets() {
        return moduleTargets.clone();
    }

    /** Chassis speed magnitude in meters per second. */
    public double velocity() {
        return Math.hypot(speeds.vx, speeds.vy);
    }

    /** Chassis rotation rate in radians per second. */
    public double omega() {
        return speeds.omega;
    }

    /** Odometry update rate in hertz; the CTRE period is a fraction of a second. */
    public double odometryHz() {
        return 1.0 / Math.max(odometryPeriodSeconds, 1e-6);
    }

    /** True when the robot is moving faster than the supplied threshold. */
    public boolean isMoving(double thresholdMetersPerSecond) {
        return velocity() > thresholdMetersPerSecond;
    }

    public int moduleCount() {
        return moduleStates.length;
    }

    /** True when the reported and commanded module counts match the expected count. */
    public boolean hasModuleCount(int expected) {
        return moduleStates.length == expected && moduleTargets.length == expected;
    }
}
