package frc.robot.simulation;

import dev.doglog.DogLog;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SendableChooserSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Robot;
import org.junit.jupiter.api.Test;

import java.util.HashSet;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class RobotSimulationTest {
    @Test
    void runsSelectedAutonomousAndReturnsToDisabled() {
        assertTrue(HAL.initialize(500, 0), "WPILib HAL must initialize");
        assertTrue(RobotBase.isSimulation(), "The scenario must run with desktop hardware simulation");
        DriverStationSim.resetData();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setJoystickIsXbox(0, true);
        DriverStationSim.setJoystickAxisCount(0, 6);
        DriverStationSim.setJoystickButtonCount(0, 10);
        DriverStationSim.setJoystickPOVCount(0, 1);
        DriverStationSim.notifyNewData();
        SimHooks.pauseTiming();

        CommandScheduler scheduler = CommandScheduler.getInstance();
        Set<String> initializedCommands = new HashSet<>();
        Set<String> finishedCommands = new HashSet<>();
        scheduler.onCommandInitialize(command -> initializedCommands.add(command.getName()));
        scheduler.onCommandFinish(command -> finishedCommands.add(command.getName()));

        NetworkTableInstance networkTables = NetworkTableInstance.getDefault();
        try (SteppableRobot robot = new SteppableRobot();
                SendableChooserSim chooser = new SendableChooserSim("/SmartDashboard/Auto choices/");
                var led = networkTables.getStringTopic("/Elastic/LED/State").subscribe("")) {
            robot.robotInit();
            robot.simulationInit();
            robot.cycle();
            assertEquals("DISABLED", led.get(), "Robot must report disabled at startup");

            chooser.setSelected("Taxi (timed)");
            assertTrue(networkTables.waitForListenerQueue(2.0),
                    "NetworkTables must deliver the simulated chooser selection");
            SmartDashboard.updateValues();
            DriverStationSim.setAutonomous(true);
            DriverStationSim.setEnabled(true);
            robot.cycle();
            assertEquals("AUTONOMOUS", led.get(), "The simulated Driver Station must enable autonomous");
            assertTrue(initializedCommands.contains("Taxi (timed)"),
                    () -> "Autonomous must start the selected taxi; commands started: " + initializedCommands);

            for (int cycle = 0; cycle < 110; cycle++) {
                robot.cycle();
            }
            assertTrue(finishedCommands.contains("Taxi (timed)"),
                    "The selected taxi command must finish within 2.2 simulated seconds");

            DriverStationSim.setEnabled(false);
            robot.cycle();
            assertEquals("DISABLED", led.get(), "Robot must report disabled after autonomous");
        } finally {
            DriverStationSim.resetData();
            DriverStationSim.notifyNewData();
            scheduler.cancelAll();
            DogLog.setEnabled(false);
            DataLogManager.stop();
            SimHooks.resumeTiming();
        }
    }

    private static final class SteppableRobot extends Robot {
        void cycle() {
            DriverStationSim.notifyNewData();
            // Let CTRE's background simulation notifier run without blocking this test loop.
            SimHooks.stepTimingAsync(getPeriod());
            loopFunc();
        }
    }
}
