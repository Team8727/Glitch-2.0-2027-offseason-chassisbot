package frc.robot.Drivetrain;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import dev.doglog.DogLog;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.sysid.SysIdRoutine;
import frc.robot.Vision.Vision;

import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;

import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Volts;

/**
 * MK5n swerve drivetrain with CTRE odometry and AprilTag vision fusion.
 */
public class CTRESwerveDrivetrain extends TunerConstants.TunerSwerveDrivetrain
        implements Subsystem, DrivetrainIO {

    private Vision m_vision = null;
    private int m_lastVisionMeasurementCount = 0;

    private static final double kSimLoopPeriod = 0.004;
    private Notifier m_simNotifier = null;
    private double m_lastSimTime;

    private boolean m_hasAppliedOperatorPerspective = false;

    private final SwerveRequest.SysIdSwerveTranslation m_translationCharacterization =
            new SwerveRequest.SysIdSwerveTranslation();
    private final SwerveRequest.SysIdSwerveSteerGains m_steerCharacterization =
            new SwerveRequest.SysIdSwerveSteerGains();
    private final SwerveRequest.SysIdSwerveRotation m_rotationCharacterization =
            new SwerveRequest.SysIdSwerveRotation();

    private final SysIdRoutine m_sysIdRoutineTranslation = new SysIdRoutine(
            new SysIdRoutine.Config(
                    null,
                    Volts.of(4),
                    null,
                    state -> SignalLogger.writeString("SysIdTranslation_State", state.toString())),
            new SysIdRoutine.Mechanism(
                    output -> setControl(m_translationCharacterization.withVoltage(output)),
                    null,
                    this));

    private final SysIdRoutine m_sysIdRoutineSteer = new SysIdRoutine(
            new SysIdRoutine.Config(
                    null,
                    Volts.of(7),
                    null,
                    state -> SignalLogger.writeString("SysIdSteer_State", state.toString())),
            new SysIdRoutine.Mechanism(
                    volts -> setControl(m_steerCharacterization.withVoltage(volts)),
                    null,
                    this));

    private final SysIdRoutine m_sysIdRoutineRotation = new SysIdRoutine(
            new SysIdRoutine.Config(
                    Volts.of(Math.PI / 6).per(Second),
                    Volts.of(Math.PI),
                    null,
                    state -> SignalLogger.writeString("SysIdRotation_State", state.toString())),
            new SysIdRoutine.Mechanism(
                    output -> {
                        setControl(m_rotationCharacterization.withRotationalRate(output.in(Volts)));
                        SignalLogger.writeDouble("Rotational_Rate", output.in(Volts));
                    },
                    null,
                    this));

    private SysIdRoutine m_sysIdRoutineToApply = m_sysIdRoutineTranslation;

    public CTRESwerveDrivetrain(
            SwerveDrivetrainConstants<?> drivetrainConstants,
            SwerveModuleConstants<?, ?, ?>... modules) {
        super(drivetrainConstants, modules);
        if (Utils.isSimulation()) {
            startSimThread();
        }
    }

    public CTRESwerveDrivetrain(
            SwerveDrivetrainConstants<?> drivetrainConstants,
            double odometryUpdateFrequency,
            SwerveModuleConstants<?, ?, ?>... modules) {
        super(drivetrainConstants, odometryUpdateFrequency, modules);
        if (Utils.isSimulation()) {
            startSimThread();
        }
    }

    public Command applyRequest(Supplier<SwerveRequest> request) {
        return run(() -> setControl(request.get()));
    }

    public void setVision(Vision vision) {
        m_vision = vision;
    }

    public int getLastVisionMeasurementCount() {
        return m_lastVisionMeasurementCount;
    }

    @Override
    public DrivetrainInputs inputs() {
        SwerveDriveState state = getState();
        return new DrivetrainInputs(
                state.Pose,
                state.Velocity,
                state.ModuleVelocities,
                state.ModuleTargets,
                getOperatorForwardDirection(),
                state.OdometryPeriod);
    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return m_sysIdRoutineToApply.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return m_sysIdRoutineToApply.dynamic(direction);
    }

    public void setSysIdRoutine(int routine) {
        m_sysIdRoutineToApply = switch (routine) {
            case 1 -> m_sysIdRoutineSteer;
            case 2 -> m_sysIdRoutineRotation;
            default -> m_sysIdRoutineTranslation;
        };
    }

    @Override
    public void periodic() {
        if (!m_hasAppliedOperatorPerspective || RobotState.isDisabled()) {
            MatchState.getAlliance().ifPresent(allianceColor -> {
                setOperatorForwardDirection(allianceColor);
                m_hasAppliedOperatorPerspective = true;
            });
        }

        if (m_vision == null) {
            m_lastVisionMeasurementCount = 0;
            return;
        }

        Pose2d reference = getState().Pose;
        m_vision.periodic(reference);
        List<Vision.Measurement> measurements = m_vision.drainMeasurements(reference);
        m_lastVisionMeasurementCount = measurements.size();

        for (Vision.Measurement measurement : measurements) {
            double linearStdDev = measurement.linearStandardDeviationMeters();
            addVisionMeasurement(
                    measurement.pose(),
                    measurement.timestampSeconds(),
                    VecBuilder.fill(linearStdDev, linearStdDev, Vision.Measurement.ANGULAR_STD_DEV));
        }

        if (DogLog.isEnabled()) {
            DogLog.log("Vision/MeasurementCount", measurements.size());
            DogLog.log("Vision/Active", m_vision.isVisionActive());
            DogLog.log("Vision/Enabled", m_vision.isEnabled());
            DogLog.log("Vision/Configured", m_vision.areTransformsConfigured());
            if (!measurements.isEmpty()) {
                double avgDistance = measurements.stream()
                        .mapToDouble(Vision.Measurement::avgDistanceMeters)
                        .average()
                        .orElse(-1.0);
                DogLog.log("Vision/AvgTagDistance", avgDistance);
            }
        }
    }

    @Override
    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
        super.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds);
    }

    @Override
    public void addVisionMeasurement(
            Pose2d visionRobotPoseMeters,
            double timestampSeconds,
            Matrix<N3, N1> visionMeasurementStdDevs) {
        super.addVisionMeasurement(
                visionRobotPoseMeters,
                timestampSeconds,
                visionMeasurementStdDevs);
    }

    @Override
    public Optional<Pose2d> samplePoseAt(double timestampSeconds) {
        return super.samplePoseAt(timestampSeconds);
    }

    private void startSimThread() {
        m_lastSimTime = Utils.getCurrentTimeSeconds();

        m_simNotifier = new Notifier(() -> {
            final double currentTime = Utils.getCurrentTimeSeconds();
            double deltaTime = currentTime - m_lastSimTime;
            m_lastSimTime = currentTime;
            updateSimState(deltaTime, RobotController.getBatteryVoltage());
        });
        m_simNotifier.startPeriodic(kSimLoopPeriod);
    }
}
