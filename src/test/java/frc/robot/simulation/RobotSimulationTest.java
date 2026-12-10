package frc.robot.simulation;

import com.pathplanner.lib.path.PathPlannerPath;
import dev.doglog.DogLog;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SendableChooserSim;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Robot;
import org.junit.jupiter.api.Test;

import java.util.HashSet;
import java.util.Set;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

class RobotSimulationTest {
    private static final double POSITION_TOLERANCE_METERS = 0.25;
    private static final double HEADING_TOLERANCE_DEGREES = 10.0;
    private static final double AUTONOMOUS_LIMIT_SECONDS = 6.0;

    @Test
    void driveForwardReachesPathPlannerGoalAndReturnsToDisabled() throws Exception {
        assertTrue(HAL.initialize(500, 0), "WPILib HAL must initialize");
        assertTrue(RobotBase.isSimulation(), "The scenario must run with desktop hardware simulation");
        DriverStationSim.resetData();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.setJoystickIsXbox(0, true);
        DriverStationSim.setJoystickAxisCount(0, 6);
        DriverStationSim.setJoystickButtonCount(0, 10);
        DriverStationSim.setJoystickPOVCount(0, 1);
        DriverStationSim.notifyNewData();

        PathPlannerPath path = PathPlannerPath.fromPathFile("DriveForward");
        var waypoints = path.getWaypoints();
        Pose2d goal = new Pose2d(waypoints.get(waypoints.size() - 1).anchor(), path.getGoalEndState().rotation());
        CommandScheduler scheduler = CommandScheduler.getInstance();
        Set<Command> initializedCommands = new HashSet<>();
        Set<Command> finishedCommands = new HashSet<>();
        scheduler.onCommandInitialize(initializedCommands::add);
        scheduler.onCommandFinish(finishedCommands::add);

        NetworkTableInstance networkTables = NetworkTableInstance.getDefault();
        try (PacedRobot robot = new PacedRobot();
                SendableChooserSim chooser = new SendableChooserSim("/SmartDashboard/Auto choices/");
                var activeAuto = networkTables.getStringTopic("/SmartDashboard/Auto choices/active").subscribe("");
                var led = networkTables.getStringTopic("/Elastic/LED/State").subscribe("")) {
            robot.robotInit();
            robot.simulationInit();
            robot.startClock();
            robot.cycle();
            assertEquals("DISABLED", led.get(), "Robot must report disabled at startup");

            chooser.setSelected("Drive Forward");
            assertTrue(networkTables.waitForListenerQueue(2.0),
                    "NetworkTables must deliver the simulated chooser selection");
            robot.cycle();
            robot.cycle();
            assertEquals("Drive Forward", activeAuto.get(), "The dashboard must select the deployed PathPlanner auto");
            var autoChooser = (SendableChooser<?>) SmartDashboard.getData("Auto choices");
            var field = (Field2d) SmartDashboard.getData("Field");
            Command selectedAuto = (Command) autoChooser.getSelected();
            assertNotNull(selectedAuto, "The Drive Forward auto must be available in the dashboard chooser");

            DriverStationSim.setAutonomous(true);
            DriverStationSim.setEnabled(true);
            robot.cycle();
            assertEquals("AUTONOMOUS", led.get(), "The simulated Driver Station must enable autonomous");
            assertTrue(initializedCommands.contains(selectedAuto), "Autonomous must start the selected command");
            int cycleLimit = (int) Math.ceil(AUTONOMOUS_LIMIT_SECONDS / robot.getPeriod());
            for (int cycle = 0; cycle < cycleLimit && !finishedCommands.contains(selectedAuto); cycle++) {
                robot.cycle();
            }
            assertTrue(finishedCommands.contains(selectedAuto), "Drive Forward must finish within six seconds");

            Pose2d observed = field.getRobotPose();
            double positionError = observed.getTranslation().getDistance(goal.getTranslation());
            double headingError = Math.abs(observed.getRotation().minus(goal.getRotation()).getDegrees());
            System.out.printf("Drive Forward goal %s, observed %s, error %.3f m and %.2f degrees%n",
                    goal, observed, positionError, headingError);
            assertTrue(positionError <= POSITION_TOLERANCE_METERS,
                    () -> "Drive Forward goal " + goal + ", observed " + observed
                            + "; position error must be at most " + POSITION_TOLERANCE_METERS + " m");
            assertTrue(headingError <= HEADING_TOLERANCE_DEGREES,
                    () -> "Drive Forward goal " + goal + ", observed " + observed
                            + "; heading error must be at most " + HEADING_TOLERANCE_DEGREES + " degrees");

            DriverStationSim.setEnabled(false);
            robot.cycle();
            assertEquals("DISABLED", led.get(), "Robot must report disabled after autonomous");
        } finally {
            DriverStationSim.resetData();
            DriverStationSim.notifyNewData();
            scheduler.cancelAll();
            DogLog.setEnabled(false);
            DataLogManager.stop();
        }
    }

    private static final class PacedRobot extends Robot {
        private final ArrayBlockingQueue<Boolean> ticks = new ArrayBlockingQueue<>(1);
        private final Notifier clock = new Notifier(() -> ticks.offer(true));

        void startClock() {
            // Use the WPILib clock so Phoenix's physics and odometry run at their normal rates.
            clock.startPeriodic(getPeriod());
        }

        void cycle() throws InterruptedException {
            assertNotNull(ticks.poll(1, TimeUnit.SECONDS), "The simulated robot loop clock must tick");
            DriverStationSim.notifyNewData();
            loopFunc();
        }

        @Override
        public void close() {
            clock.close();
            super.close();
        }
    }
}
