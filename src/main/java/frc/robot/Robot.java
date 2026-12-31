package frc.robot;

import com.pathplanner.lib.commands.PathfindingCommand;
import com.ctre.phoenix6.SignalLogger;
import dev.doglog.DogLog;
import dev.doglog.DogLogOptions;
import org.wpilib.net.WebServer;
import org.wpilib.system.DataLogManager;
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
import org.wpilib.system.Filesystem;
import org.wpilib.system.RobotController;
import org.wpilib.framework.TimedRobot;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;

/**
 * Robot lifecycle and logging.
 */
public class Robot extends TimedRobot {
    private final RobotContainer container;
    private double lastLoopStartSeconds = -1.0;
    private double loopTimeMs = 0.0;

    public Robot() {
        // Disable CTRE's hoot auto-logging before any Phoenix device is constructed.
        // It was filling the roboRIO storage and causing the "50 MB free" warnings.
        SignalLogger.enableAutoLogging(false);
        SignalLogger.stop();

        WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
        DataLogManager.logNetworkTables(false);
        DataLogManager.start();

        DogLog.setOptions(new DogLogOptions()
                .withCaptureConsole(true)
                .withCaptureDs(true)
                .withLogExtras(true));
        DogLog.setEnabled(true);
        DogLog.log("Robot/SerialNumber", RobotController.getSerialNumber());

        container = new RobotContainer();

        CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
    }

    @Override
    public void robotPeriodic() {
        double now = RobotController.getTime() / 1_000_000.0;
        if (lastLoopStartSeconds > 0.0) {
            loopTimeMs = (now - lastLoopStartSeconds) * 1000.0;
        }
        lastLoopStartSeconds = now;

        container.updateTelemetry(loopTimeMs);
        CommandScheduler.getInstance().run();

        DogLog.log("Robot/BatteryVoltage", RobotController.getBatteryVoltage());
        DogLog.log("Robot/VisionActive", container.getVision().isVisionActive());
        DogLog.log("Robot/VisionEnabled", container.getVision().isEnabled());
        DogLog.log("Robot/DrivetrainPoseX", container.getDrivetrain().getState().Pose.getX());
        DogLog.log("Robot/DrivetrainPoseY", container.getDrivetrain().getState().Pose.getY());
        DogLog.log(
                "Robot/DrivetrainHeadingDeg",
                container.getDrivetrain().getState().Pose.getRotation().getDegrees());
    }

    @Override
    public void disabledStart() {
        container.updateLEDs();
    }

    @Override
    public void disabledPeriodic() {
        container.trySeedPoseFromVision();
    }

    @Override
    public void autonomousStart() {
        CommandScheduler.getInstance().cancelAll();
        Command auto = container.getAutonomousCommand();
        if (auto != null) {
            CommandScheduler.getInstance().schedule(auto);
        }
    }

    @Override
    public void teleopStart() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void utilityStart() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void simulationPeriodic() {}

    public static boolean isRedAlliance() {
        return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
    }

    public RobotContainer getContainer() {
        return container;
    }
}
