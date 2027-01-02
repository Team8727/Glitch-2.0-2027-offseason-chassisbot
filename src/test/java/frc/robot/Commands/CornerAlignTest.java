package frc.robot.Commands;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Proves the corner-alignment control law drives the robot toward the target
 * pose and reports alignment only inside tolerance. These tests run on fake
 * poses; the actual swerve response still needs a bench check.
 */
class CornerAlignTest {

    private static final double DEG = Math.PI / 180.0;

    @Test
    @DisplayName("Left target matches the specified room pose")
    void leftTargetMatchesSpec() {
        Pose2d target = CornerAlignConstants.LEFT_CORNER_POSE;
        assertEquals(0.7017, target.getX(), 1e-9, "left x should be the backed-off tag 13/5 pose");
        assertEquals(2.6102, target.getY(), 1e-9, "left y should keep clearance from the back wall");
        assertEquals(130.6, target.getRotation().getDegrees(), 1e-9, "left heading should be +130.6 deg");
    }

    @Test
    @DisplayName("Right target matches the specified room pose")
    void rightTargetMatchesSpec() {
        Pose2d target = CornerAlignConstants.RIGHT_CORNER_POSE;
        assertEquals(3.4893, target.getX(), 1e-9, "right x should be the backed-off tag 8/12 pose");
        assertEquals(2.6102, target.getY(), 1e-9, "right y should keep clearance from the back wall");
        assertEquals(49.4, target.getRotation().getDegrees(), 1e-9, "right heading should be +49.4 deg");
    }

    @Test
    @DisplayName("At the target the command is aligned and commands no motion")
    void atTargetIsAlignedAndStill() {
        Pose2d target = CornerAlignConstants.LEFT_CORNER_POSE;
        CornerAlign.Output out = CornerAlign.compute(target, target);

        assertTrue(out.atSetpoint(), "being exactly on target must count as aligned");
        assertEquals(0.0, out.velocityX(), 1e-9, "aligned robot must not translate");
        assertEquals(0.0, out.velocityY(), 1e-9, "aligned robot must not translate");
        assertEquals(0.0, out.omega(), 1e-9, "aligned robot must not rotate");
    }

    @Test
    @DisplayName("Position and heading inside tolerance count as aligned")
    void insideToleranceIsAligned() {
        Pose2d target = new Pose2d(1.0, 1.0, new Rotation2d());
        Pose2d current = new Pose2d(1.04, 1.0, Rotation2d.fromDegrees(1.5));

        assertTrue(CornerAlign.compute(current, target).atSetpoint(),
                "0.04 m / 1.5 deg error is inside the 0.05 m / 2 deg tolerance");
    }

    @Test
    @DisplayName("Position error beyond tolerance is not aligned")
    void positionOutsideToleranceIsNotAligned() {
        Pose2d target = new Pose2d(1.0, 1.0, new Rotation2d());
        Pose2d current = new Pose2d(1.06, 1.0, new Rotation2d());

        assertFalse(CornerAlign.compute(current, target).atSetpoint(),
                "0.06 m error is outside the 0.05 m tolerance");
    }

    @Test
    @DisplayName("Heading error beyond tolerance is not aligned")
    void headingOutsideToleranceIsNotAligned() {
        Pose2d target = new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(3.0));
        Pose2d current = new Pose2d(1.0, 1.0, new Rotation2d());

        assertFalse(CornerAlign.compute(current, target).atSetpoint(),
                "3 deg error is outside the 2 deg tolerance");
    }

    @Test
    @DisplayName("A target ahead along +X drives the robot forward")
    void drivesTowardTargetAlongFieldX() {
        Pose2d current = new Pose2d(0.0, 0.0, new Rotation2d());
        Pose2d target = new Pose2d(1.0, 0.0, new Rotation2d());

        CornerAlign.Output out = CornerAlign.compute(current, target);

        assertEquals(CornerAlignConstants.MAX_SPEED_METERS_PER_SECOND, out.velocityX(), 1e-9,
                "1 m error at kP=2.0 clips to the 0.8 m/s clamp");
        assertEquals(0.0, out.velocityY(), 1e-9, "no lateral error means no lateral command");
    }

    @Test
    @DisplayName("Field velocity is rotated into the robot frame")
    void fieldVelocityIsRotatedIntoRobotFrame() {
        // Robot faces +Y; the target is 1 m ahead in the field +Y direction.
        Pose2d current = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(90.0));
        Pose2d target = new Pose2d(0.0, 1.0, Rotation2d.fromDegrees(90.0));

        CornerAlign.Output out = CornerAlign.compute(current, target);

        assertEquals(CornerAlignConstants.MAX_SPEED_METERS_PER_SECOND, out.velocityX(), 1e-9,
                "a target directly ahead in the field should be a pure forward robot command");
        assertEquals(0.0, out.velocityY(), 1e-9,
                "a target directly ahead in the field should have no lateral robot command");
    }

    @Test
    @DisplayName("A positive heading error produces a positive rotation rate")
    void headingErrorSignDrivesOmega() {
        Pose2d current = new Pose2d(0.0, 0.0, new Rotation2d());
        Pose2d target = new Pose2d(0.2, 0.0, Rotation2d.fromDegrees(30.0));

        CornerAlign.Output out = CornerAlign.compute(current, target);

        assertEquals(CornerAlignConstants.HEADING_KP * 30.0 * DEG, out.omega(), 1e-9,
                "omega should be kP times the heading error");
        assertTrue(out.omega() > 0.0, "CCW heading error must command a CCW rotation");
    }

    @Test
    @DisplayName("Angular rate is clamped at the maximum")
    void omegaIsClamped() {
        Pose2d current = new Pose2d(0.0, 0.0, new Rotation2d());
        Pose2d target = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(179.0));

        CornerAlign.Output out = CornerAlign.compute(current, target);

        assertEquals(CornerAlignConstants.MAX_OMEGA_RADIANS_PER_SECOND, out.omega(), 1e-9,
                "a large heading error must clamp to the angular rate limit");
    }

    @Test
    @DisplayName("Linear speed magnitude is clamped for a far target")
    void linearSpeedIsClamped() {
        Pose2d current = new Pose2d(0.0, 0.0, new Rotation2d());
        Pose2d target = new Pose2d(10.0, 10.0, new Rotation2d());

        CornerAlign.Output out = CornerAlign.compute(current, target);

        assertEquals(0.8, CornerAlignConstants.MAX_SPEED_METERS_PER_SECOND, 1e-9,
                "corner alignment must travel at 0.8 m/s while away from the target");
        assertEquals(CornerAlignConstants.MAX_SPEED_METERS_PER_SECOND,
                Math.hypot(out.velocityX(), out.velocityY()), 1e-9,
                "a far target must clip the commanded speed magnitude to the limit");
    }

    @Test
    @DisplayName("Small errors outside tolerance still command a creep speed")
    void minimumCreepSpeedOutsideTolerance() {
        Pose2d current = new Pose2d(0.0, 0.0, new Rotation2d());
        Pose2d target = new Pose2d(0.06, 0.0, new Rotation2d());

        CornerAlign.Output out = CornerAlign.compute(current, target);

        assertEquals(CornerAlignConstants.MIN_SPEED_METERS_PER_SECOND, out.velocityX(), 1e-9,
                "the final 6 cm should command the creep speed, not a tiny voltage that stalls");
    }

    @Test
    @DisplayName("The alignment status helper matches the setpoint output")
    void isAlignedMatchesCompute() {
        Pose2d target = CornerAlignConstants.LEFT_CORNER_POSE;
        assertTrue(CornerAlign.isAligned(target, target),
                "the target pose itself must report aligned");
        assertFalse(CornerAlign.isAligned(new Pose2d(0.0, 0.0, Rotation2d.ZERO), target),
                "a distant pose must report not aligned");
    }

    @Test
    @DisplayName("Heading error wraps the short way across +/-180 deg")
    void headingErrorWrapsTheShortWay() {
        Pose2d current = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(170.0));
        Pose2d target = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(-170.0));

        CornerAlign.Output out = CornerAlign.compute(current, target);

        assertEquals(20.0 * DEG, out.headingErrorRadians(), 1e-9,
                "170 -> -170 deg is a +20 deg short turn, not -340 deg");
        assertTrue(out.omega() > 0.0, "the short turn is CCW and must command a positive rate");
    }
}
