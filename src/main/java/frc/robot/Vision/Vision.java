package frc.robot.Vision;

import dev.doglog.DogLog;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.system.Timer;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * PhotonVision logic layer for the front and back RubikPi cameras.
 *
 * <p>This class owns every policy decision: which estimates are trustworthy, how
 * stale they may be, and how much to trust them. It reads hardware through
 * {@link VisionIO}, so it contains no PhotonVision types and can be unit-tested
 * with a fake IO layer.
 *
 * <p>Real-robot vision is disabled until both camera transforms are measured and
 * {@link VisionConstants#CAMERA_TRANSFORMS_CONFIGURED} is set to true.
 */
public class Vision {
    public record Measurement(
            Pose2d pose,
            double timestampSeconds,
            double avgDistanceMeters,
            double maxAmbiguity,
            double linearStandardDeviationMeters) {
        /** Vision never controls heading; Pigeon 2 is authoritative. */
        public static final double ANGULAR_STD_DEV = 1e6;
    }

    private final VisionIO io;
    private final DoubleSupplier clockSeconds;
    private final BooleanSupplier transformsConfigured;
    private final boolean simulation;
    private final List<Measurement> pending = new ArrayList<>();

    private boolean enabled = true;
    private boolean warnedTransformsMissing = false;
    private double latestAcceptedTimestamp = -1.0;
    private Optional<Pose2d> latestAcceptedPose = Optional.empty();
    private int lastAcceptedCount = 0;

    /** Production vision: PhotonVision cameras, WPILib clock, configured transforms. */
    public Vision() {
        this(new PhotonVisionIO(),
                Timer::getMonotonicTimestamp,
                () -> VisionConstants.CAMERA_TRANSFORMS_CONFIGURED);
    }

    /**
     * Testable vision logic layer.
     *
     * @param io hardware seam; a fake in tests
     * @param clockSeconds monotonic clock in seconds, used for staleness checks
     * @param transformsConfigured whether the measured camera transforms are in place
     */
    Vision(VisionIO io, DoubleSupplier clockSeconds, BooleanSupplier transformsConfigured) {
        this.io = io;
        this.clockSeconds = clockSeconds;
        this.transformsConfigured = transformsConfigured;
        this.simulation = io.isSimulation();
    }

    public void periodic(Pose2d referencePose) {
        if (simulation) {
            return;
        }
        if (!areTransformsConfigured()) {
            if (!warnedTransformsMissing) {
                warnedTransformsMissing = true;
                DriverStationErrors.reportWarning(
                        "Vision disabled: measure the front and back camera transforms "
                                + "and set VisionConstants.CAMERA_TRANSFORMS_CONFIGURED = true.",
                        false);
            }
            return;
        }
        if (!enabled) {
            return;
        }
        process();
    }

    public List<Measurement> drainMeasurements(Pose2d referencePose) {
        if (simulation) {
            io.updateSimulation(new Pose3d(referencePose));
            if (enabled) {
                process();
            }
        }
        List<Measurement> output = List.copyOf(pending);
        pending.clear();
        return output;
    }

    public Optional<Pose2d> getLatestAcceptedPose() {
        return latestAcceptedPose;
    }

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
    }

    public boolean isEnabled() {
        return enabled;
    }

    public boolean areTransformsConfigured() {
        return simulation || transformsConfigured.getAsBoolean();
    }

    public boolean isVisionActive() {
        return hasRecentPose(VisionConstants.MAX_MEASUREMENT_AGE_SECONDS);
    }

    /** True when the last accepted pose is no older than {@code maxAgeSeconds}. */
    public boolean hasRecentPose(double maxAgeSeconds) {
        return areTransformsConfigured()
                && enabled
                && latestAcceptedTimestamp > 0.0
                && clockSeconds.getAsDouble() - latestAcceptedTimestamp <= maxAgeSeconds;
    }

    public int getLastAcceptedCount() {
        return lastAcceptedCount;
    }

    public boolean isFrontConnected() {
        return io.isConnected(VisionConstants.FRONT_CAMERA);
    }

    public boolean isBackConnected() {
        return io.isConnected(VisionConstants.BACK_CAMERA);
    }

    /** Drains the IO layer once and keeps only the estimates that pass every gate. */
    private void process() {
        int accepted = 0;
        for (VisionIO.CameraFrame frame : io.drainFrames()) {
            int acceptedThisFrame = acceptEstimates(frame);
            accepted += acceptedThisFrame;

            DogLog.log("Vision/" + frame.cameraName() + "/Connected", frame.connected());
            DogLog.log("Vision/" + frame.cameraName() + "/HasTargets", frame.hasTargets());
            DogLog.log("Vision/" + frame.cameraName() + "/Accepted", acceptedThisFrame);
        }
        lastAcceptedCount = accepted;
    }

    private int acceptEstimates(VisionIO.CameraFrame frame) {
        int accepted = 0;
        for (VisionIO.PoseEstimate estimate : frame.estimates()) {
            if (!VisionMeasurementFilter.isPoseHeightValid(estimate.estimatedPose())) {
                continue;
            }

            Pose2d fieldPose = estimate.estimatedPose().toPose2d();
            if (!VisionMeasurementFilter.isPoseInField(
                    fieldPose,
                    VisionConstants.activeFieldLayout(),
                    VisionConstants.FIELD_MARGIN_METERS)) {
                continue;
            }

            List<VisionIO.TargetObservation> targets = estimate.targets();
            if (targets.isEmpty()) {
                continue;
            }

            double avgDistance = averageDistanceMeters(targets);
            double maxAmbiguity = maxAmbiguity(targets);
            if (avgDistance > VisionConstants.MAX_DISTANCE_METERS) {
                continue;
            }
            if (!estimate.multiTag()
                    && !VisionMeasurementFilter.shouldAcceptSingleTag(maxAmbiguity, avgDistance)) {
                continue;
            }

            double timestamp = estimate.timestampSeconds();
            if (!simulation
                    && clockSeconds.getAsDouble() - timestamp
                            > VisionConstants.MAX_MEASUREMENT_AGE_SECONDS) {
                continue;
            }

            pending.add(new Measurement(
                    fieldPose,
                    timestamp,
                    avgDistance,
                    maxAmbiguity,
                    VisionMeasurementFilter.linearStdDev(avgDistance)));
            latestAcceptedPose = Optional.of(fieldPose);
            latestAcceptedTimestamp = timestamp;
            accepted++;

            DogLog.log("Vision/" + frame.cameraName() + "/LastPoseX", fieldPose.getX());
            DogLog.log("Vision/" + frame.cameraName() + "/LastPoseY", fieldPose.getY());
            DogLog.log("Vision/" + frame.cameraName() + "/LastDistance", avgDistance);
            DogLog.log("Vision/" + frame.cameraName() + "/LastAmbiguity", maxAmbiguity);
            DogLog.log("Vision/" + frame.cameraName() + "/MultiTag", estimate.multiTag());
        }
        return accepted;
    }

    private static double averageDistanceMeters(List<VisionIO.TargetObservation> targets) {
        double sum = 0.0;
        for (VisionIO.TargetObservation target : targets) {
            sum += target.distanceMeters();
        }
        return sum / targets.size();
    }

    private static double maxAmbiguity(List<VisionIO.TargetObservation> targets) {
        double max = -1.0;
        for (VisionIO.TargetObservation target : targets) {
            max = Math.max(max, target.ambiguity());
        }
        return max;
    }
}
