package frc.robot.Vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

/**
 * PhotonVision implementation of {@link VisionIO} for the two front RubikPi
 * cameras.
 *
 * <p>All PhotonVision types stay in this file. The pose estimation and the
 * simulation cameras live here; {@link Vision} only sees {@link CameraFrame}s.
 */
final class PhotonVisionIO implements VisionIO {

    private static final class Camera {
        final String name;
        final Transform3d robotToCamera;
        final PhotonCamera camera;
        final PhotonPoseEstimator estimator;
        PhotonCameraSim simulation;

        Camera(String name, Transform3d robotToCamera) {
            this.name = name;
            this.robotToCamera = robotToCamera;
            this.camera = new PhotonCamera(name);
            this.estimator = new PhotonPoseEstimator(VisionConstants.FIELD_LAYOUT, robotToCamera);
        }
    }

    private final List<Camera> cameras = new ArrayList<>();
    private final boolean simulation;
    private final VisionSystemSim visionSim;

    PhotonVisionIO() {
        simulation = RobotBase.isSimulation();
        cameras.add(new Camera(
                VisionConstants.FRONT_LEFT_CAMERA, VisionConstants.ROBOT_TO_FRONT_LEFT));
        cameras.add(new Camera(
                VisionConstants.FRONT_RIGHT_CAMERA, VisionConstants.ROBOT_TO_FRONT_RIGHT));

        if (simulation) {
            visionSim = new VisionSystemSim("photonSim");
            visionSim.addAprilTags(VisionConstants.FIELD_LAYOUT);
            SimCameraProperties properties = new SimCameraProperties();
            properties.setCalibration(
                    VisionConstants.SIM_WIDTH,
                    VisionConstants.SIM_HEIGHT,
                    Rotation2d.fromDegrees(VisionConstants.SIM_FOV_DEG));
            properties.setCalibError(0.25, 0.08);
            properties.setFPS(VisionConstants.SIM_FPS);
            properties.setAvgLatencyMs(VisionConstants.SIM_AVG_LATENCY_MS);
            properties.setLatencyStdDevMs(VisionConstants.SIM_LATENCY_STD_DEV_MS);

            for (Camera camera : cameras) {
                camera.simulation = new PhotonCameraSim(camera.camera, properties);
                visionSim.addCamera(camera.simulation, camera.robotToCamera);
            }
        } else {
            visionSim = null;
        }
    }

    @Override
    public List<String> cameraNames() {
        List<String> names = new ArrayList<>(cameras.size());
        for (Camera camera : cameras) {
            names.add(camera.name);
        }
        return List.copyOf(names);
    }

    @Override
    public boolean isConnected(String cameraName) {
        for (Camera camera : cameras) {
            if (camera.name.equals(cameraName)) {
                return camera.camera.isConnected();
            }
        }
        return false;
    }

    @Override
    public List<CameraFrame> drainFrames() {
        List<CameraFrame> frames = new ArrayList<>(cameras.size());
        for (Camera camera : cameras) {
            frames.add(drainCamera(camera));
        }
        return List.copyOf(frames);
    }

    @Override
    public void updateSimulation(Pose3d robotPose) {
        if (visionSim != null) {
            visionSim.update(robotPose);
        }
    }

    @Override
    public boolean isSimulation() {
        return simulation;
    }

    private CameraFrame drainCamera(Camera camera) {
        List<PhotonPipelineResult> results = camera.camera.getAllUnreadResults();
        List<PoseEstimate> estimates = new ArrayList<>();
        boolean hasTargets = false;

        if (results != null) {
            for (PhotonPipelineResult result : results) {
                hasTargets |= result.hasTargets();
                Optional<EstimatedRobotPose> estimate =
                        camera.estimator.estimateCoprocMultiTagPose(result);
                boolean multiTag = estimate.isPresent();
                if (estimate.isEmpty()) {
                    estimate = camera.estimator.estimateLowestAmbiguityPose(result);
                }
                if (estimate.isPresent()) {
                    estimates.add(toPoseEstimate(estimate.get(), multiTag));
                }
            }
        }

        return new CameraFrame(camera.name, camera.camera.isConnected(), hasTargets, estimates);
    }

    private PoseEstimate toPoseEstimate(EstimatedRobotPose robotPose, boolean multiTag) {
        List<TargetObservation> targets = new ArrayList<>();
        if (robotPose.targetsUsed != null) {
            for (PhotonTrackedTarget target : robotPose.targetsUsed) {
                targets.add(new TargetObservation(
                        target.getBestCameraToTarget().getTranslation().getNorm(),
                        target.getPoseAmbiguity()));
            }
        }
        double timestamp = simulation ? Timer.getFPGATimestamp() : robotPose.timestampSeconds;
        return new PoseEstimate(robotPose.estimatedPose, timestamp, multiTag, targets);
    }
}
