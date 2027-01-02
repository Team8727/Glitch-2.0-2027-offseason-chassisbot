package frc.robot.Vision;

import dev.doglog.DogLog;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.concurrent.atomic.AtomicReference;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Proves the vision logic layer's acceptance policy without PhotonVision or a
 * camera. Each test supplies one {@link VisionIO.CameraFrame} and asserts what
 * the layer keeps. Hardware behavior (real poses, real latency) still needs a
 * bench check.
 */
class VisionTest {
    private static final Pose2d REFERENCE = new Pose2d(0.0, 0.0, Rotation2d.ZERO);

    private final AtomicReference<Double> clock = new AtomicReference<>(100.0);
    private FakeVisionIO io;
    private Vision vision;

    @BeforeAll
    static void quietLogging() {
        // HAL must be initialized before any static initializer that calls HAL
        // (DogLog reports usage when it loads), otherwise the JVM crashes.
        HAL.initialize();
        // DogLog defaults to enabled and would create a log writer inside the test JVM.
        DogLog.setEnabled(false);
    }

    @BeforeEach
    void createVision() {
        io = new FakeVisionIO(
                VisionConstants.FRONT_CAMERA, VisionConstants.BACK_CAMERA);
        vision = new Vision(io, clock::get, () -> true);
    }

    @Test
    @DisplayName("A close multi-tag estimate is accepted and reported")
    void acceptsGoodMultiTagEstimate() {
        queueFrame(VisionConstants.FRONT_CAMERA, estimate(3.0, 4.0, 0.1, 99.9, true, 2.0, 0.15));

        List<Vision.Measurement> measurements = drain();

        assertEquals(1, measurements.size(), "one good multi-tag estimate should be fused");
        assertEquals(3.0, measurements.get(0).pose().getX(), 1e-9);
        assertEquals(4.0, measurements.get(0).pose().getY(), 1e-9);
        assertEquals(1, vision.getLastAcceptedCount());
        assertTrue(vision.getLatestAcceptedPose().isPresent(), "latest pose should be remembered");
    }

    @Test
    @DisplayName("A pose outside the field margin is rejected")
    void rejectsEstimateOutsideField() {
        queueFrame(VisionConstants.FRONT_CAMERA, estimate(-2.0, 4.0, 0.1, 99.9, true, 2.0, 0.15));

        assertTrue(drain().isEmpty(), "off-field pose must not be fused");
        assertEquals(0, vision.getLastAcceptedCount());
    }

    @Test
    @DisplayName("A pose with an implausible height is rejected")
    void rejectsBadPoseHeight() {
        queueFrame(VisionConstants.FRONT_CAMERA, estimate(3.0, 4.0, 1.0, 99.9, true, 2.0, 0.15));

        assertTrue(drain().isEmpty(), "a 1 m high pose is not plausible");
    }

    @Test
    @DisplayName("A tag beyond the maximum distance is rejected")
    void rejectsFarTarget() {
        queueFrame(VisionConstants.FRONT_CAMERA, estimate(3.0, 4.0, 0.1, 99.9, true, 5.0, 0.15));

        assertTrue(
                drain().isEmpty(),
                "targets past " + VisionConstants.MAX_DISTANCE_METERS + " m are too uncertain");
    }

    @Test
    @DisplayName("A single-tag estimate with high ambiguity is rejected")
    void rejectsAmbiguousSingleTag() {
        queueFrame(VisionConstants.FRONT_CAMERA, estimate(3.0, 4.0, 0.1, 99.9, false, 2.0, 0.3));

        assertTrue(
                drain().isEmpty(),
                "single-tag ambiguity above " + VisionConstants.MAX_AMBIGUITY + " is not trustworthy");
    }

    @Test
    @DisplayName("A close, low-ambiguity single-tag estimate is accepted")
    void acceptsLowAmbiguitySingleTag() {
        queueFrame(VisionConstants.FRONT_CAMERA, estimate(3.0, 4.0, 0.1, 99.9, false, 2.0, 0.1));

        assertEquals(1, drain().size(), "a clean single tag should be fused");
    }

    @Test
    @DisplayName("Multi-tag estimates skip the single-tag ambiguity gate")
    void multiTagIgnoresAmbiguityGate() {
        queueFrame(VisionConstants.FRONT_CAMERA, estimate(3.0, 4.0, 0.1, 99.9, true, 2.0, 0.9));

        assertEquals(
                1,
                drain().size(),
                "multi-tag geometry resolves ambiguity, so the gate should not apply");
    }

    @Test
    @DisplayName("A measurement older than the age limit is rejected")
    void rejectsStaleMeasurement() {
        clock.set(100.0);
        queueFrame(
                VisionConstants.FRONT_CAMERA,
                estimate(
                        3.0,
                        4.0,
                        0.1,
                        100.0 - VisionConstants.MAX_MEASUREMENT_AGE_SECONDS - 1.0,
                        true,
                        2.0,
                        0.15));

        assertTrue(
                drain().isEmpty(),
                "a measurement past the "
                        + VisionConstants.MAX_MEASUREMENT_AGE_SECONDS
                        + " s limit must be rejected");
    }

    @Test
    @DisplayName("A measurement just inside the age limit is accepted")
    void acceptsFreshMeasurement() {
        clock.set(100.0);
        queueFrame(VisionConstants.FRONT_CAMERA, estimate(3.0, 4.0, 0.1, 99.8, true, 2.0, 0.15));

        assertEquals(1, drain().size(), "a 0.2 s old measurement is fresh");
    }

    @Test
    @DisplayName("Disabling vision stops the layer from draining frames")
    void doesNotProcessWhenDisabled() {
        vision.setEnabled(false);
        queueFrame(VisionConstants.FRONT_CAMERA, estimate(3.0, 4.0, 0.1, 99.9, true, 2.0, 0.15));

        assertTrue(drain().isEmpty(), "disabled vision must not fuse poses");
    }

    @Test
    @DisplayName("Vision is inactive until a fresh measurement arrives, then goes stale")
    void tracksVisionActivity() {
        assertFalse(vision.isVisionActive(), "no measurement yet means vision is inactive");

        queueFrame(VisionConstants.FRONT_CAMERA, estimate(3.0, 4.0, 0.1, 100.0, true, 2.0, 0.15));
        drain();
        assertTrue(vision.isVisionActive(), "a just-accepted measurement should mark vision active");

        clock.set(100.0 + VisionConstants.MAX_MEASUREMENT_AGE_SECONDS + 0.1);
        assertFalse(vision.isVisionActive(), "vision should go inactive once the measurement ages out");
    }

    @Test
    @DisplayName("The final-approach grace window can still see a recent vision pose")
    void keepsRecentPoseAvailableForFinalApproach() {
        queueFrame(VisionConstants.FRONT_CAMERA, estimate(3.0, 4.0, 0.1, 100.0, true, 2.0, 0.15));
        drain();

        clock.set(100.0 + VisionConstants.MAX_MEASUREMENT_AGE_SECONDS + 0.2);
        assertFalse(vision.isVisionActive(), "vision is stale for the normal active check");
        assertTrue(vision.hasRecentPose(1.5),
                "a 0.7 s old pose is still usable for the short blind final approach");

        clock.set(100.0 + 2.0);
        assertFalse(vision.hasRecentPose(1.5),
                "after the grace window the pose must no longer authorize motion");
    }

    @Test
    @DisplayName("Accepted counts add up across both cameras")
    void countsAcceptedAcrossCameras() {
        queueFrame(VisionConstants.FRONT_CAMERA, estimate(3.0, 4.0, 0.1, 99.9, true, 2.0, 0.15));
        queueFrame(VisionConstants.BACK_CAMERA, estimate(5.0, 4.0, 0.1, 99.9, true, 2.0, 0.15));

        assertEquals(2, drain().size(), "both cameras should be drained");
        assertEquals(2, vision.getLastAcceptedCount());
    }

    @Test
    @DisplayName("Camera connectivity comes from the IO layer")
    void reportsCameraConnectivity() {
        io.setConnected(VisionConstants.FRONT_CAMERA, true);
        io.setConnected(VisionConstants.BACK_CAMERA, false);

        assertTrue(vision.isFrontConnected());
        assertFalse(vision.isBackConnected());
    }

    @Test
    @DisplayName("Unmeasured camera transforms keep real vision disabled")
    void skipsProcessingWhenTransformsAreNotConfigured() {
        Vision unconfigured = new Vision(io, clock::get, () -> false);
        queueFrame(VisionConstants.FRONT_CAMERA, estimate(3.0, 4.0, 0.1, 99.9, true, 2.0, 0.15));

        unconfigured.periodic(REFERENCE);

        assertFalse(unconfigured.areTransformsConfigured(), "transforms are not measured yet");
        assertTrue(
                unconfigured.drainMeasurements(REFERENCE).isEmpty(),
                "vision must stay off until the camera transforms are measured");
    }

    /** Runs one control loop: periodic() reads the IO layer, then drain() returns what it kept. */
    private List<Vision.Measurement> drain() {
        vision.periodic(REFERENCE);
        return vision.drainMeasurements(REFERENCE);
    }

    private void queueFrame(String cameraName, VisionIO.PoseEstimate estimate) {
        io.queueFrame(new VisionIO.CameraFrame(cameraName, true, true, List.of(estimate)));
    }

    private static VisionIO.PoseEstimate estimate(
            double x,
            double y,
            double z,
            double timestampSeconds,
            boolean multiTag,
            double distanceMeters,
            double ambiguity) {
        return new VisionIO.PoseEstimate(
                new Pose3d(x, y, z, new Rotation3d()),
                timestampSeconds,
                multiTag,
                List.of(new VisionIO.TargetObservation(distanceMeters, ambiguity)));
    }
}
