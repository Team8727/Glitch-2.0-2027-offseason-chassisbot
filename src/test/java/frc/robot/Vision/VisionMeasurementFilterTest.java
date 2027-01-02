package frc.robot.Vision;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class VisionMeasurementFilterTest {
    @Test
    void acceptsPoseInsideField() {
        assertTrue(VisionMeasurementFilter.isPoseInField(
                new Pose2d(3.0, 4.0, Rotation2d.ZERO),
                VisionConstants.FIELD_LAYOUT,
                VisionConstants.FIELD_MARGIN_METERS));
    }

    @Test
    void rejectsPoseOutsideMargin() {
        assertFalse(VisionMeasurementFilter.isPoseInField(
                new Pose2d(-2.0, 4.0, Rotation2d.ZERO),
                VisionConstants.FIELD_LAYOUT,
                VisionConstants.FIELD_MARGIN_METERS));
    }

    @Test
    void rejectsBadPoseHeight() {
        assertTrue(VisionMeasurementFilter.isPoseHeightValid(
                new Pose3d(0.0, 0.0, 0.1, new org.wpilib.math.geometry.Rotation3d())));
        assertFalse(VisionMeasurementFilter.isPoseHeightValid(
                new Pose3d(0.0, 0.0, 1.0, new org.wpilib.math.geometry.Rotation3d())));
    }

    @Test
    void scalesLinearStdDevWithDistance() {
        assertEquals(0.05, VisionMeasurementFilter.linearStdDev(0.0), 1e-9);
        assertEquals(0.08, VisionMeasurementFilter.linearStdDev(2.0), 1e-9,
                "2 m should give 0.02 * 2^2 = 0.08 m; the old 0.10 baseline made vision useless at room distances");
        assertTrue(VisionMeasurementFilter.linearStdDev(2.0)
                > VisionMeasurementFilter.linearStdDev(1.0));
    }

    @Test
    void acceptsOnlyLowErrorMultiTagSolutions() {
        assertTrue(VisionMeasurementFilter.shouldAcceptMultiTag(0.5),
                "a good multi-tag fit should be accepted");
        assertTrue(VisionMeasurementFilter.shouldAcceptMultiTag(3.0),
                "exactly the threshold should be accepted");
        assertFalse(VisionMeasurementFilter.shouldAcceptMultiTag(30.0),
                "a 30 px mixed-wall multi-tag fit must be rejected");
        assertFalse(VisionMeasurementFilter.shouldAcceptMultiTag(-1.0),
                "a missing reprojection error must not pass");
    }

    @Test
    void acceptsOnlyLowAmbiguityCloseTags() {
        assertTrue(VisionMeasurementFilter.shouldAcceptSingleTag(0.1, 2.0));
        assertFalse(VisionMeasurementFilter.shouldAcceptSingleTag(0.3, 2.0));
        assertFalse(VisionMeasurementFilter.shouldAcceptSingleTag(-1.0, 2.0));
        assertFalse(VisionMeasurementFilter.shouldAcceptSingleTag(0.1, 5.0));
    }

    @Test
    void normalizesSteerOffsets() {
        assertEquals(-0.1, VisionMeasurementFilter.normalizeOffsetRotations(0.1), 1e-9);
        assertEquals(0.1, VisionMeasurementFilter.normalizeOffsetRotations(0.9), 1e-9);
        assertEquals(0.1, VisionMeasurementFilter.normalizeOffsetRotations(-0.1), 1e-9);
    }
}
