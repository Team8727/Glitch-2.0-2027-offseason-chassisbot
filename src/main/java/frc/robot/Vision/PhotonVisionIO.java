package frc.robot.Vision;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;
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
 * PhotonVision implementation of {@link VisionIO} for the front and back
 * RubikPi cameras.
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
            this.estimator = new PhotonPoseEstimator(
                    VisionConstants.activeFieldLayout(), robotToCamera);
        }
    }

    private final List<Camera> cameras = new ArrayList<>();
    private final boolean simulation;
    private final VisionSystemSim visionSim;

    PhotonVisionIO() {
        simulation = RobotBase.isSimulation();
        try {
            cameras.add(new Camera(
                    VisionConstants.FRONT_CAMERA, VisionConstants.ROBOT_TO_FRONT));
            cameras.add(new Camera(
                    VisionConstants.BACK_CAMERA, VisionConstants.ROBOT_TO_BACK));
        } catch (Throwable t) {
            // PhotonVision's native library is not loadable on this platform (e.g. a
            // SystemCore alpha whose libphotontargetingJNI needs libcscore). Run the
            // robot without vision instead of crashing the whole program on startup.
            cameras.clear();
            System.err.println(
                    "[Vision] PhotonVision unavailable, running without vision: " + t);
        }

        if (simulation) {
            visionSim = new VisionSystemSim("photonSim");
            visionSim.addAprilTags(VisionConstants.activeFieldLayout());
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
                if (multiTag) {
                    double reprojectionError = result.getMultiTagResult()
                            .map(r -> r.estimatedPose.bestReprojErr)
                            .orElse(Double.POSITIVE_INFINITY);
                    if (!VisionMeasurementFilter.shouldAcceptMultiTag(reprojectionError)) {
                        estimate = Optional.empty();
                        multiTag = false;
                    }
                }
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
        double timestamp = simulation ? Timer.getMonotonicTimestamp() : robotPose.timestampSeconds;
        return new PoseEstimate(robotPose.estimatedPose, timestamp, multiTag, targets);
    }
}
