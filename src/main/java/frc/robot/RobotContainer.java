package frc.robot;

import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;
import org.wpilib.tunable.Selectable;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.button.TunableTriggers;
import frc.robot.Autos.Autos;
import frc.robot.Commands.CornerAlign;
import frc.robot.Commands.CornerAlignConstants;
import frc.robot.Commands.SteerOffsetCalibration;
import frc.robot.Drivetrain.CTRESwerveDrivetrain;
import frc.robot.Drivetrain.DrivetrainTelemetry;
import frc.robot.Drivetrain.TunerConstants;
import frc.robot.Subsystems.LEDSubsystem;
import frc.robot.Vision.Vision;

/**
 * Robot-wide wiring: drivetrain, vision, LEDs, autos, and driver bindings.
 */
public class RobotContainer {
    public static final double MAX_SPEED = 0.8 * TunerConstants.kMaxLinearVelocity;
    public static final double HARDWOOD_MAX_SPEED = 1.1;
    public static final double MAX_ANGULAR_RATE = TunerConstants.kMaxAngularVelocity;
    public static final String FLOOR_SURFACE_TUNABLE = "Floor Surface";

    private final CTRESwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    private final Vision vision = new Vision();
    private final LEDSubsystem leds = LEDSubsystem.getInstance();
    private final Autos autos = new Autos(drivetrain);
    private final CommandXboxController controller = new CommandXboxController(0);
    private final DrivetrainTelemetry telemetry;
    private final Selectable<String> floorSurface = new Selectable<>();

    private final SwerveRequest.FieldCentric fieldCentric = new SwerveRequest.FieldCentric()
            .withDeadband(MAX_SPEED * 0.1)
            .withRotationalDeadband(MAX_ANGULAR_RATE * 0.1)
            .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage);

    private final SwerveRequest.RobotCentric robotCentric = new SwerveRequest.RobotCentric()
            .withDeadband(MAX_SPEED * 0.1)
            .withRotationalDeadband(MAX_ANGULAR_RATE * 0.1)
            .withDriveRequestType(SwerveModule.DriveRequestType.OpenLoopVoltage);

    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

    private boolean robotCentricEnabled = true;
    private boolean seededFromVision = false;
    private LEDSubsystem.Mode lastLedMode = null;

    public RobotContainer() {
        drivetrain.setVision(vision);
        telemetry = new DrivetrainTelemetry(drivetrain);

        configureBindings();
        floorSurface.addDefault("Carpet", "Carpet");
        floorSurface.add("Hardwood", "Hardwood");
        Tunables.publish(FLOOR_SURFACE_TUNABLE, floorSurface);
        TunableBoolean calibrateOffsets = Tunables.addBoolean("Calibrate Steer Offsets", false);
        TunableTriggers.tuned(calibrateOffsets)
                .onTrue(SteerOffsetCalibration.create(drivetrain));
    }

    private double driveSpeedLimit() {
        return "Hardwood".equals(floorSurface.getSelected())
                ? Math.min(MAX_SPEED, HARDWOOD_MAX_SPEED)
                : MAX_SPEED;
    }

    private void configureBindings() {
        drivetrain.setDefaultCommand(drivetrain.applyRequest(() -> {
            double speedLimit = driveSpeedLimit();
            double vx = -controller.getLeftY() * speedLimit;
            double vy = -controller.getLeftX() * speedLimit;
            double omega = -controller.getRightX() * MAX_ANGULAR_RATE;

            if (robotCentricEnabled) {
                return robotCentric
                        .withVelocityX(vx)
                        .withVelocityY(vy)
                        .withRotationalRate(omega);
            }
            return fieldCentric
                    .withVelocityX(vx)
                    .withVelocityY(vy)
                    .withRotationalRate(omega);
        }));

        RobotModeTriggers.disabled()
                .whileTrue(drivetrain.applyRequest(() -> idle).ignoringDisable(true));

        controller.a().whileTrue(drivetrain.applyRequest(() -> brake));
        controller.b().onTrue(Commands.runOnce(() -> {
            robotCentricEnabled = !robotCentricEnabled;
            DriverStationErrors.reportWarning(
                    "Drive mode: " + (robotCentricEnabled ? "robot-centric" : "field-centric"),
                    false);
        }));
        controller.menu().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));
        controller.x().onTrue(drivetrain.runOnce(
                () -> vision.getLatestAcceptedPose().ifPresent(drivetrain::resetPose)));
        controller.leftTrigger().or(controller.leftBumper()).whileTrue(CornerAlign.create(
                drivetrain, vision, CornerAlignConstants.LEFT_CORNER_POSE));
        controller.rightTrigger().or(controller.rightBumper()).whileTrue(CornerAlign.create(
                drivetrain, vision, CornerAlignConstants.RIGHT_CORNER_POSE));
        controller.view().onTrue(Commands.runOnce(() -> {
            vision.setEnabled(!vision.isEnabled());
            DriverStationErrors.reportWarning(
                    "Vision fusion " + (vision.isEnabled() ? "enabled" : "disabled"), false);
        }));
    }

    /**
     * Displays the team fire / event color for the current robot state. Only runs on
     * a state change so a temporary override is not cleared every loop.
     */
    public void updateLEDs() {
        LEDSubsystem.Mode mode = LEDSubsystem.resolveMode(
                RobotState.isDisabled(),
                RobotState.isAutonomous(),
                vision.isVisionActive(),
                org.wpilib.system.RobotController.getBatteryVoltage());
        if (mode == lastLedMode) {
            return;
        }
        lastLedMode = mode;
        leds.setMode(mode);
    }

    public void updateTelemetry(double loopTimeMs) {
        updateLEDs();
        telemetry.publishHealth(
                org.wpilib.system.RobotController.getBatteryVoltage(),
                loopTimeMs,
                vision.isVisionActive(),
                vision.getLastAcceptedCount(),
                vision.isFrontConnected(),
                vision.isBackConnected(),
                lastLedMode == null ? "init" : lastLedMode.name());
        var pose = drivetrain.getState().Pose;
        telemetry.publishCornerAlignment(
                CornerAlign.isAligned(pose, CornerAlignConstants.LEFT_CORNER_POSE),
                CornerAlign.isAligned(pose, CornerAlignConstants.RIGHT_CORNER_POSE));
    }

    public void trySeedPoseFromVision() {
        if (seededFromVision) {
            return;
        }
        vision.getLatestAcceptedPose().ifPresent(pose -> {
            drivetrain.resetPose(pose);
            seededFromVision = true;
        });
    }

    public Command getAutonomousCommand() {
        return autos.getSelected();
    }

    public boolean isAutosConfigured() {
        return autos.isConfigured();
    }

    public CTRESwerveDrivetrain getDrivetrain() {
        return drivetrain;
    }

    public Vision getVision() {
        return vision;
    }

    public DrivetrainTelemetry getTelemetry() {
        return telemetry;
    }
}
