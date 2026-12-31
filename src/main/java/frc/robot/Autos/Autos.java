package frc.robot.Autos;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.ctre.phoenix6.swerve.SwerveRequest;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import frc.robot.Drivetrain.CTRESwerveDrivetrain;
import frc.robot.Drivetrain.TunerConstants;
import frc.robot.Robot;
import org.json.simple.parser.ParseException;

import java.io.IOException;
import java.util.Set;

/**
 * PathPlanner configuration and generic offseason validation autos.
 */
public class Autos {
    private static final String DRIVE_FORWARD = "DriveForward";
    private static final String CIRCLE = "Circle";

    private final CTRESwerveDrivetrain drivetrain;
    private final Selectable<Command> chooser = new Selectable<>();
    private boolean autoBuilderConfigured = false;

    public Autos(CTRESwerveDrivetrain drivetrain) {
        this.drivetrain = drivetrain;
        configureAutoBuilder();
        buildChooser();
        Tunables.publish("Auto choices", chooser);
    }

    private void configureAutoBuilder() {
        try {
            RobotConfig config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(
                    () -> drivetrain.getState().Pose,
                    drivetrain::resetPose,
                    () -> drivetrain.getState().Velocity,
                    (speeds, feedforwards) -> drivetrain.setControl(
                            new SwerveRequest.ApplyRobotVelocity().withVelocity(speeds)),
                    new PPHolonomicDriveController(
                            new PIDConstants(5.0, 0.0, 0.0),
                            new PIDConstants(3.0, 0.0, 0.0)),
                    config,
                    Robot::isRedAlliance,
                    drivetrain);
            autoBuilderConfigured = true;
        } catch (Exception e) {
            DriverStationErrors.reportError(
                    "Failed to configure PathPlanner. Check deploy/pathplanner/settings.json: "
                            + e.getMessage(),
                    true);
        }
    }

    private void buildChooser() {
        chooser.addDefault("None", Commands.none());
        chooser.add("Taxi (timed)", timedTaxi());
        addPathOption("Drive Forward", DRIVE_FORWARD);
        addPathOption("Circle", CIRCLE);
        if (autoBuilderConfigured) {
            chooser.add(
                    "Pathfind to (3, 4, 0)",
                    AutoBuilder.pathfindToPose(
                            new Pose2d(3.0, 4.0, new Rotation2d()),
                            new PathConstraints(
                                    TunerConstants.kMaxLinearVelocity,
                                    TunerConstants.kMaxLinearAcceleration,
                                    TunerConstants.kMaxAngularVelocity,
                                    TunerConstants.kMaxAngularAcceleration)));
        }
    }

    private void addPathOption(String label, String pathName) {
        if (!autoBuilderConfigured) {
            return;
        }
        try {
            PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
            chooser.add(label, followPath(path));
        } catch (IOException | ParseException e) {
            DriverStationErrors.reportError(
                    "Failed to load PathPlanner path " + pathName + ": " + e.getMessage(), false);
        }
    }

    private Command followPath(PathPlannerPath path) {
        return Commands.defer(() -> {
            PathPlannerPath selected = Robot.isRedAlliance() ? path.flipPath() : path;
            Pose2d start = selected.getStartingHolonomicPose().orElse(new Pose2d());
            return Commands.sequence(
                    Commands.runOnce(() -> drivetrain.resetPose(start)),
                    AutoBuilder.followPath(selected));
        }, Set.of(drivetrain));
    }

    private Command timedTaxi() {
        return Commands.sequence(
                        Commands.runOnce(() -> drivetrain.resetPose(
                                new Pose2d(1.5, 4.0, new Rotation2d()))),
                        Commands.run(
                                        () -> drivetrain.setControl(
                                                new SwerveRequest.ApplyRobotVelocity()
                                                        .withVelocity(new ChassisVelocities(1.2, 0.0, 0.0))),
                                        drivetrain)
                                .withTimeout(1.8),
                        Commands.runOnce(() -> drivetrain.setControl(new SwerveRequest.Idle())))
                .withName("Taxi (timed)");
    }

    public String getSelectedName() {
        return getSelected().getName();
    }

    public Command getSelected() {
        Command selected = chooser.getSelected();
        return selected != null ? selected : Commands.none();
    }

    public boolean isConfigured() {
        return autoBuilderConfigured;
    }
}
