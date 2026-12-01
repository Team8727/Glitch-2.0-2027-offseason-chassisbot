package frc.robot.Vision;

import edu.wpi.first.math.geometry.Pose3d;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Test double for {@link VisionIO}: records what the logic layer asks for and
 * replays frames the test supplies. No PhotonVision, no cameras, no network.
 */
final class FakeVisionIO implements VisionIO {
    private final Map<String, Boolean> connected = new LinkedHashMap<>();
    private final List<CameraFrame> queued = new ArrayList<>();
    private Pose3d lastSimulationPose;
    private int simulationUpdates;

    FakeVisionIO(String... cameraNames) {
        for (String name : cameraNames) {
            connected.put(name, true);
        }
    }

    void setConnected(String cameraName, boolean isConnected) {
        connected.put(cameraName, isConnected);
    }

    void queueFrame(CameraFrame frame) {
        queued.add(frame);
    }

    Pose3d lastSimulationPose() {
        return lastSimulationPose;
    }

    int simulationUpdates() {
        return simulationUpdates;
    }

    @Override
    public List<String> cameraNames() {
        return List.copyOf(connected.keySet());
    }

    @Override
    public boolean isConnected(String cameraName) {
        return connected.getOrDefault(cameraName, false);
    }

    @Override
    public List<CameraFrame> drainFrames() {
        List<CameraFrame> drained = List.copyOf(queued);
        queued.clear();
        return drained;
    }

    @Override
    public void updateSimulation(Pose3d robotPose) {
        lastSimulationPose = robotPose;
        simulationUpdates++;
    }

    @Override
    public boolean isSimulation() {
        return false;
    }
}
