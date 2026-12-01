package frc.robot.Drivetrain;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;

import java.util.Optional;
import java.util.function.Consumer;

/**
 * Hardware seam around the swerve drivetrain.
 *
 * <p>{@link CTRESwerveDrivetrain} is the real implementation: it owns the four
 * MK5n modules, the Pigeon 2, and the CTRE odometry thread. Everything that only
 * needs to read or command the drivetrain can depend on this interface instead,
 * so a fake or a simulated drivetrain can be dropped in for tests and replay.
 *
 * <p>Requests and states stay in CTRE types because that is the protocol the
 * drivetrain already speaks; the seam is about hardware versus logic, not about
 * hiding Phoenix. {@link #inputs()} is the vendor-free snapshot for logic code.
 */
public interface DrivetrainIO {

    /** Latest drivetrain state as a hardware-free snapshot. */
    DrivetrainInputs inputs();

    /** Applies a swerve request to the modules. */
    void setControl(SwerveRequest request);

    /** Overwrites the fused pose, for example after a vision seed. */
    void resetPose(Pose2d pose);

    /** Aligns field-centric driving with the current heading. */
    void seedFieldCentric();

    /** Sets the operator perspective used by field-centric requests. */
    void setOperatorPerspectiveForward(Rotation2d rotation);

    /** Adds a vision pose to the CTRE pose estimator. */
    void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);

    /** Pose at a past timestamp, used by vision latency compensation. */
    Optional<Pose2d> samplePoseAt(double timestampSeconds);

    /** Registers the CTRE telemetry callback that runs after each odometry update. */
    void registerTelemetry(Consumer<SwerveDriveState> consumer);
}
