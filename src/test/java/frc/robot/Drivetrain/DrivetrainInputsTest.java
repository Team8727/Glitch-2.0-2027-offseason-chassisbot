package frc.robot.Drivetrain;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Proves the vendor-free drivetrain snapshot carries the numbers the logic layer
 * needs and cannot be used to mutate live drivetrain state. Hardware behavior
 * still needs a bench check.
 */
class DrivetrainInputsTest {

    @Test
    @DisplayName("Speed is the magnitude of the chassis velocity")
    void speedIsVelocityMagnitude() {
        DrivetrainInputs inputs = inputs(new ChassisSpeeds(3.0, 4.0, 0.5));

        assertEquals(5.0, inputs.speedMetersPerSecond(), 1e-9);
        assertEquals(0.5, inputs.omegaRadiansPerSecond(), 1e-9);
    }

    @Test
    @DisplayName("Odometry hertz is derived from the CTRE period")
    void odometryHzFromPeriod() {
        assertEquals(50.0, inputs(new ChassisSpeeds(), 0.02).odometryHz(), 1e-9);
    }

    @Test
    @DisplayName("A zero period does not divide by zero")
    void zeroPeriodIsGuarded() {
        assertEquals(1e6, inputs(new ChassisSpeeds(), 0.0).odometryHz(), 1e-6);
    }

    @Test
    @DisplayName("isMoving compares against the supplied threshold")
    void isMovingUsesThreshold() {
        DrivetrainInputs moving = inputs(new ChassisSpeeds(0.5, 0.0, 0.0));
        assertTrue(moving.isMoving(0.1));
        assertFalse(moving.isMoving(0.9));

        DrivetrainInputs still = inputs(new ChassisSpeeds());
        assertFalse(still.isMoving(0.0));
    }

    @Test
    @DisplayName("Module count matches the four MK5n modules")
    void moduleCountMatchesModules() {
        DrivetrainInputs inputs = inputs(new ChassisSpeeds());

        assertEquals(4, inputs.moduleCount());
        assertTrue(inputs.hasModuleCount(4));
        assertFalse(inputs.hasModuleCount(3));
    }

    @Test
    @DisplayName("Module arrays are copied in and out")
    void moduleArraysAreDefensivelyCopied() {
        SwerveModuleState[] states = moduleStates();
        DrivetrainInputs inputs = new DrivetrainInputs(
                new Pose2d(), new ChassisSpeeds(), states, states, Rotation2d.kZero, 0.02);

        states[0] = new SwerveModuleState(99.0, Rotation2d.kZero);
        assertEquals(1.0, inputs.moduleStates()[0].speedMetersPerSecond, 1e-9,
                "mutating the source array must not change the snapshot");

        SwerveModuleState[] returned = inputs.moduleStates();
        assertNotSame(returned, inputs.moduleStates(), "each accessor call returns its own copy");
        returned[0] = new SwerveModuleState(99.0, Rotation2d.kZero);
        assertEquals(1.0, inputs.moduleStates()[0].speedMetersPerSecond, 1e-9,
                "mutating the returned array must not change the snapshot");
    }

    @Test
    @DisplayName("Null module arrays become empty arrays, not exceptions")
    void nullModuleArraysBecomeEmpty() {
        DrivetrainInputs inputs = new DrivetrainInputs(
                new Pose2d(), new ChassisSpeeds(), null, null, Rotation2d.kZero, 0.02);

        assertEquals(0, inputs.moduleCount());
        assertFalse(inputs.hasModuleCount(4));
    }

    private static DrivetrainInputs inputs(ChassisSpeeds speeds) {
        return inputs(speeds, 0.02);
    }

    private static DrivetrainInputs inputs(ChassisSpeeds speeds, double odometryPeriodSeconds) {
        return new DrivetrainInputs(
                new Pose2d(1.0, 2.0, Rotation2d.kZero),
                speeds,
                moduleStates(),
                moduleStates(),
                Rotation2d.kZero,
                odometryPeriodSeconds);
    }

    private static SwerveModuleState[] moduleStates() {
        return new SwerveModuleState[] {
            new SwerveModuleState(1.0, Rotation2d.kZero),
            new SwerveModuleState(2.0, Rotation2d.kZero),
            new SwerveModuleState(3.0, Rotation2d.kZero),
            new SwerveModuleState(4.0, Rotation2d.kZero),
        };
    }
}
