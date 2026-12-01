package frc.robot.Vision;

import edu.wpi.first.math.geometry.Pose3d;

import java.util.List;

/**
 * Hardware seam for AprilTag vision.
 *
 * <p>The real implementation, {@link PhotonVisionIO}, owns the PhotonVision
 * cameras and pose estimators. Everything crossing this interface is already an
 * estimated robot pose expressed in plain WPILib types, so the logic layer
 * ({@link Vision}) never imports a vendor class and can be unit-tested with a
 * fake. That is the same split the LED code uses: {@code LedOutput} hides the
 * CANdle, {@code CandleLEDs} owns the pattern logic.
 *
 * <p>Contract: {@link #drainFrames()} returns only what arrived since the
 * previous call. The logic layer decides which estimates are trustworthy.
 */
public interface VisionIO {

    /** One detected tag, reduced to the numbers the acceptance filter needs. */
    record TargetObservation(double distanceMeters, double ambiguity) {}

    /** One camera's estimate of where the robot is on the field. */
    record PoseEstimate(
            Pose3d estimatedPose,
            double timestampSeconds,
            boolean multiTag,
            List<TargetObservation> targets) {
        public PoseEstimate {
            targets = targets == null ? List.of() : List.copyOf(targets);
        }
    }

    /** Everything one camera produced since the previous drain. */
    record CameraFrame(
            String cameraName,
            boolean connected,
            boolean hasTargets,
            List<PoseEstimate> estimates) {
        public CameraFrame {
            estimates = estimates == null ? List.of() : List.copyOf(estimates);
        }
    }

    /** Camera names in a stable order. */
    List<String> cameraNames();

    /** True when the named camera is reachable on the network. */
    boolean isConnected(String cameraName);

    /** Frames produced since the last call; clears the pending set. */
    List<CameraFrame> drainFrames();

    /** Advances simulated cameras to the given robot pose. No-op on hardware. */
    void updateSimulation(Pose3d robotPose);

    /** True when this IO layer is driving simulated cameras instead of hardware. */
    boolean isSimulation();
}
