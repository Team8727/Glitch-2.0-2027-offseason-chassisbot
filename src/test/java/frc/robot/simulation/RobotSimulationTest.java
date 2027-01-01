package frc.robot.simulation;

import com.pathplanner.lib.path.PathPlannerPath;
import dev.doglog.DogLog;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.RobotController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.Notifier;
import org.wpilib.framework.RobotBase;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import frc.robot.Robot;
import frc.robot.Subsystems.LEDSubsystem;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

class RobotSimulationTest {
    private static final double POSITION_TOLERANCE_METERS = 0.25;
    private static final double HEADING_TOLERANCE_DEGREES = 10.0;
    private static final double PATH_TOLERANCE_METERS = 0.25;

    @Test
    void followsDriveForwardAndCircleAndReturnsToDisabled() throws Exception {
        assertTrue(HAL.initialize(), "WPILib HAL must initialize");
        assertTrue(RobotBase.isSimulation(), "The scenario must run with desktop hardware simulation");
        DriverStationSim.resetData();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.setJoystickIsGamepad(0, true);
        DriverStationSim.setJoystickAxesMaximumIndex(0, 6);
        DriverStationSim.setJoystickButtonsMaximumIndex(0, 10);
        DriverStationSim.setJoystickPOVsMaximumIndex(0, 1);
        DriverStationSim.notifyNewData();

        CommandScheduler scheduler = CommandScheduler.getInstance();
        Set<Command> finishedCommands = new HashSet<>();
        scheduler.onCommandFinish(finishedCommands::add);

        try (PacedRobot robot = new PacedRobot()) {
            robot.simulationStart();
            // The paced harness calls loopFunc directly, so mirror TimedRobot startup.
            RobotState.observeUserProgramStarting();
            robot.startClock();
            assertAll("PathPlanner autos",
                    () -> runAuto(robot, finishedCommands, "Drive Forward", "DriveForward", 6.0),
                    () -> runAuto(robot, finishedCommands, "Circle", "Circle", 12.0));
        } finally {
            DriverStationSim.resetData();
            DriverStationSim.notifyNewData();
            scheduler.cancelAll();
            DogLog.setEnabled(false);
            DataLogManager.stop();
        }
    }

    private static void runAuto(PacedRobot robot, Set<Command> finishedCommands,
            String autoName, String pathFile, double timeLimitSeconds) throws Exception {
        PathPlannerPath path = PathPlannerPath.fromPathFile(pathFile);
        List<Translation2d> checkpoints = path.getPathPoses().stream().map(Pose2d::getTranslation).toList();
        var waypoints = path.getWaypoints();
        Pose2d goal = new Pose2d(waypoints.get(waypoints.size() - 1).anchor(), path.getGoalEndState().rotation());
        NetworkTableInstance networkTables = NetworkTableInstance.getDefault();
        try (var chooser = networkTables.getStringTopic("/Tunables/Auto choices/selected/tune").publish();
                var activeAuto = networkTables.getStringTopic("/Tunables/Auto choices/selected/value").subscribe("");
                var led = networkTables.getStringTopic("/Elastic/LED/State").subscribe("")) {
            robot.cycle();
            assertTrue(RobotState.isDisabled(), "Robot must be disabled before " + autoName);
            assertEquals("IDLE", led.get(), "The LED status must show idle while disabled");

            chooser.set(autoName);
            assertTrue(networkTables.waitForListenerQueue(2.0),
                    "NetworkTables must deliver the simulated chooser selection");
            robot.cycle();
            robot.cycle();
            assertEquals(autoName, activeAuto.get(), "The dashboard must select the deployed PathPlanner auto");
            Field2d field = robot.getContainer().getTelemetry().getField2d();
            Command selectedAuto = robot.getContainer().getAutonomousCommand();
            assertNotNull(selectedAuto, autoName + " must be available in the dashboard chooser");

            List<Translation2d> samples = new ArrayList<>();
            Pose2d observed;
            try {
                DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
                DriverStationSim.setEnabled(true);
                robot.cycle();
                assertTrue(RobotState.isAutonomousEnabled(),
                        "The simulated Driver Station must enable autonomous");
                var expectedLed = LEDSubsystem.resolveMode(false, true,
                        robot.getContainer().getVision().isVisionActive(), RobotController.getBatteryVoltage());
                assertEquals(expectedLed.name(), led.get(), "The dashboard must report the current autonomous LED mode");
                assertTrue(CommandScheduler.getInstance().isScheduled(selectedAuto), autoName + " must start");
                int cycleLimit = (int) Math.ceil(timeLimitSeconds / robot.getPeriod());
                for (int cycle = 0; cycle < cycleLimit && !finishedCommands.contains(selectedAuto); cycle++) {
                    robot.cycle();
                    samples.add(field.getRobotPose().getTranslation());
                }
                assertTrue(finishedCommands.contains(selectedAuto),
                        autoName + " must finish within " + timeLimitSeconds + " seconds");
                observed = field.getRobotPose();
            } finally {
                try {
                    DriverStationSim.setEnabled(false);
                    robot.cycle();
                    assertTrue(RobotState.isDisabled(), "Robot must return to disabled after " + autoName);
                    assertEquals("IDLE", led.get(), "The LED status must return to idle after " + autoName);
                } finally {
                    writeTrace(pathFile, checkpoints, samples);
                }
            }
            double positionError = observed.getTranslation().getDistance(goal.getTranslation());
            double headingError = Math.abs(observed.getRotation().minus(goal.getRotation()).getDegrees());
            System.out.printf("%s goal %s, observed %s, error %.3f m and %.2f degrees%n",
                    autoName, goal, observed, positionError, headingError);
            assertAll(autoName,
                    () -> checkRoute(autoName, checkpoints, samples),
                    () -> assertTrue(positionError <= POSITION_TOLERANCE_METERS,
                            () -> autoName + " goal " + goal + ", observed " + observed
                                    + "; position error must be at most " + POSITION_TOLERANCE_METERS + " m"),
                    () -> assertTrue(headingError <= HEADING_TOLERANCE_DEGREES,
                            () -> autoName + " goal " + goal + ", observed " + observed
                                    + "; heading error must be at most " + HEADING_TOLERANCE_DEGREES + " degrees"));
        }
    }

    private static void writeTrace(String pathFile, List<Translation2d> planned, List<Translation2d> driven)
            throws IOException {
        Path traceDir = Path.of(System.getProperty("robotSimulationTraceDir", "build/robot-simulation-traces"));
        Files.createDirectories(traceDir);
        try (var writer = Files.newBufferedWriter(traceDir.resolve(pathFile + ".csv"))) {
            writer.write("trace,x_m,y_m\n");
            for (Translation2d point : planned) {
                writer.write("planned," + point.getX() + "," + point.getY() + "\n");
            }
            for (Translation2d point : driven) {
                writer.write("driven," + point.getX() + "," + point.getY() + "\n");
            }
        }
    }

    private static void checkRoute(String autoName, List<Translation2d> checkpoints, List<Translation2d> samples) {
        assertTrue(checkpoints.size() > 2, autoName + " must contain intermediate path points");
        assertTrue(!samples.isEmpty(), autoName + " must record odometry during the path");
        int nextCheckpoint = 0;
        double maxDeviation = 0.0;
        Translation2d worstSample = samples.get(0);
        for (Translation2d sample : samples) {
            // Require coverage in route order, even where the start and finish are close.
            while (nextCheckpoint < checkpoints.size()
                    && sample.getDistance(checkpoints.get(nextCheckpoint)) <= PATH_TOLERANCE_METERS) {
                nextCheckpoint++;
            }
            double deviation = distanceToRoute(sample, checkpoints);
            if (deviation > maxDeviation) {
                maxDeviation = deviation;
                worstSample = sample;
            }
        }
        System.out.printf("%s visited %d/%d ordered path points; maximum deviation %.3f m at %s%n",
                autoName, nextCheckpoint, checkpoints.size(), maxDeviation, worstSample);
        assertEquals(checkpoints.size(), nextCheckpoint, autoName + " must visit every path point in order"
                + (nextCheckpoint < checkpoints.size() ? "; first missed point " + checkpoints.get(nextCheckpoint) : ""));
        assertTrue(maxDeviation <= PATH_TOLERANCE_METERS, autoName + " must stay within " + PATH_TOLERANCE_METERS
                + " m of the path; maximum deviation was " + maxDeviation + " m at " + worstSample);
    }

    private static double distanceToRoute(Translation2d sample, List<Translation2d> points) {
        double nearest = sample.getDistance(points.get(0));
        for (int index = 1; index < points.size(); index++) {
            Translation2d start = points.get(index - 1);
            Translation2d end = points.get(index);
            Translation2d segment = end.minus(start);
            double lengthSquared = segment.getSquaredNorm();
            if (lengthSquared > 0.0) {
                double fraction = Math.clamp(sample.minus(start).dot(segment) / lengthSquared, 0.0, 1.0);
                nearest = Math.min(nearest, sample.getDistance(start.interpolate(end, fraction)));
            }
        }
        return nearest;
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
