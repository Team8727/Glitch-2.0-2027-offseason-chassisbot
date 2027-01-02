package frc.robot.Drivetrain;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import dev.doglog.DogLog;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * Publishes swerve state to DogLog and to a stable {@code /Elastic} NT4 table.
 *
 * <p>Elastic widgets read the explicit {@code /Elastic/...} topics. Publishing
 * to one predictable table avoids the duplicate/stale topics that caused the
 * connection problems on the 2026 dashboard.
 */
public class DrivetrainTelemetry {
    private final Field2d field2d = new Field2d();
    private final NetworkTable elastic =
            NetworkTableInstance.getDefault().getTable("Elastic");

    private final DoublePublisher poseX = elastic.getDoubleTopic("Drive/PoseX").publish();
    private final DoublePublisher poseY = elastic.getDoubleTopic("Drive/PoseY").publish();
    private final DoublePublisher headingDeg =
            elastic.getDoubleTopic("Drive/HeadingDeg").publish();
    private final DoublePublisher speedMps =
            elastic.getDoubleTopic("Drive/SpeedMps").publish();
    private final DoublePublisher omegaDegPerSec =
            elastic.getDoubleTopic("Drive/OmegaDegPerSec").publish();
    private final DoublePublisher odometryHz =
            elastic.getDoubleTopic("Drive/OdometryHz").publish();
    private final DoublePublisher batteryVolts =
            elastic.getDoubleTopic("Robot/BatteryVolts").publish();
    private final DoublePublisher loopTimeMs =
            elastic.getDoubleTopic("Robot/LoopTimeMs").publish();
    private final BooleanPublisher visionActive =
            elastic.getBooleanTopic("Vision/Active").publish();
    private final DoublePublisher visionAccepted =
            elastic.getDoubleTopic("Vision/AcceptedMeasurements").publish();
    private final BooleanPublisher frontConnected =
            elastic.getBooleanTopic("Vision/FrontConnected").publish();
    private final BooleanPublisher backConnected =
            elastic.getBooleanTopic("Vision/BackConnected").publish();
    private final StringPublisher ledState =
            elastic.getStringTopic("LED/State").publish();
    private final BooleanPublisher leftCornerAligned =
            elastic.getBooleanTopic("CornerAlign/LeftAligned").publish();
    private final BooleanPublisher rightCornerAligned =
            elastic.getBooleanTopic("CornerAlign/RightAligned").publish();

    /**
     * Publishes drivetrain state. Takes the {@link DrivetrainIO} seam so a fake or
     * simulated drivetrain can drive the same dashboard widgets in tests.
     */
    public DrivetrainTelemetry(DrivetrainIO drivetrain) {
        Tunables.publish("Field", field2d);
        drivetrain.registerTelemetry(this::telemeterize);
    }

    public Field2d getField2d() {
        return field2d;
    }

    public void telemeterize(SwerveDriveState state) {
        field2d.setRobotPose(state.Pose);

        poseX.set(state.Pose.getX());
        poseY.set(state.Pose.getY());
        headingDeg.set(state.Pose.getRotation().getDegrees());
        speedMps.set(Math.hypot(state.Velocity.vx, state.Velocity.vy));
        omegaDegPerSec.set(Math.toDegrees(state.Velocity.omega));
        odometryHz.set(1.0 / Math.max(state.OdometryPeriod, 1e-6));

        DogLog.log("Drive/PoseX", state.Pose.getX());
        DogLog.log("Drive/PoseY", state.Pose.getY());
        DogLog.log("Drive/PoseHeadingDeg", state.Pose.getRotation().getDegrees());
        DogLog.log("Drive/VxMetersPerSecond", state.Velocity.vx);
        DogLog.log("Drive/VyMetersPerSecond", state.Velocity.vy);
        DogLog.log("Drive/OmegaRadiansPerSecond", state.Velocity.omega);
        DogLog.log("Drive/OdometryHz", 1.0 / Math.max(state.OdometryPeriod, 1e-6));

        SwerveModuleVelocity[] states = state.ModuleVelocities;
        SwerveModuleVelocity[] targets = state.ModuleTargets;
        for (int i = 0; i < states.length; i++) {
            DogLog.log("Drive/Module" + i + "/AngleDeg", states[i].angle.getDegrees());
            DogLog.log("Drive/Module" + i + "/SpeedMetersPerSecond", states[i].velocity);
            DogLog.log("Drive/Module" + i + "/TargetAngleDeg", targets[i].angle.getDegrees());
            DogLog.log("Drive/Module" + i + "/TargetSpeedMetersPerSecond", targets[i].velocity);
        }
    }

    public void publishHealth(
            double battery,
            double loopMs,
            boolean visionIsActive,
            int acceptedMeasurements,
            boolean frontOk,
            boolean backOk,
            String ledStateName) {
        batteryVolts.set(battery);
        loopTimeMs.set(loopMs);
        visionActive.set(visionIsActive);
        visionAccepted.set(acceptedMeasurements);
        frontConnected.set(frontOk);
        backConnected.set(backOk);
        ledState.set(ledStateName);
    }

    public void publishCornerAlignment(boolean leftAligned, boolean rightAligned) {
        leftCornerAligned.set(leftAligned);
        rightCornerAligned.set(rightAligned);
    }
}
