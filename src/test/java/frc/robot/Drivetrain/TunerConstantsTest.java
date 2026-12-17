package frc.robot.Drivetrain;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

class TunerConstantsTest {
    @Test
    void usesMk5nGearRatios() {
        assertEquals(7.03125, TunerConstants.kDriveGearRatioValue, 1e-9);
        assertEquals(287.0 / 11.0, TunerConstants.kSteerGearRatioValue, 1e-9);
    }

    @Test
    void usesExpectedFreeSpeed() {
        assertEquals(4.39, TunerConstants.kMaxLinearVelocity, 1e-9);
    }

    @Test
    void buildsFourModules() {
        assertNotNull(TunerConstants.FrontLeft);
        assertNotNull(TunerConstants.FrontRight);
        assertNotNull(TunerConstants.BackLeft);
        assertNotNull(TunerConstants.BackRight);
    }

    @Test
    void appliesTunerOffsetsToTheMatchingCanCoders() {
        assertEncoderCalibration(TunerConstants.FrontLeft, 33, -0.41552734375, "front left");
        assertEncoderCalibration(TunerConstants.FrontRight, 23, 0.080322265625, "front right");
        assertEncoderCalibration(TunerConstants.BackLeft, 13, 0.1591796875, "back left");
        assertEncoderCalibration(TunerConstants.BackRight, 43, -0.41455078125, "back right");
    }

    private static void assertEncoderCalibration(
            SwerveModuleConstants<?, ?, ?> module, int encoderId, double offsetRotations, String corner) {
        assertEquals(encoderId, module.EncoderId, corner + " CANcoder ID must match the Tuner X export");
        assertEquals(offsetRotations, module.EncoderOffset, 1e-9,
                corner + " CANcoder must receive its exported offset in rotations");
    }
}
