package frc.robot.Power;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Behavioral tests for the power policy: PDH-vs-motor totals, subsystem sums,
 * and the schema keys the Biocore-logs parser depends on. No robot, no DataLog:
 * suppliers and the log sink are fakes.
 */
class PowerTelemetryTest {

    private static PowerTelemetry.StateSnapshot enabledState() {
        return new PowerTelemetry.StateSnapshot(true, false, true, false, 42.0, "Blue");
    }

    private static PowerTelemetry.MetaSnapshot meta() {
        return new PowerTelemetry.MetaSnapshot(8727, "TEST-SERIAL", "Test Event", 14, 1, "Qualification");
    }

    private static PowerTelemetry newTelemetry(RecordingTelemetryLog log, Double pdhAmps) {
        return new PowerTelemetry(
                log,
                () -> 12.0,
                pdhAmps == null ? null : () -> pdhAmps,
                PowerTelemetryTest::enabledState,
                PowerTelemetryTest::meta);
    }

    @Test
    void motorOnlyTotalsWhenNoPdh() {
        RecordingTelemetryLog log = new RecordingTelemetryLog();
        PowerTelemetry telemetry = newTelemetry(log, null);
        telemetry.registerMotor("Drivetrain", "FLDrive", () -> 10.0);
        telemetry.registerMotor("Drivetrain", "FLSteer", () -> 2.5);

        telemetry.periodic();

        assertEquals(12.0, log.doubleValue("Power/Battery/Voltage"), 1e-9, "battery voltage logged in volts");
        assertEquals(12.5, log.doubleValue("Power/Battery/TotalCurrent"), 1e-9,
                "without a PDH the total must be the registered motor sum");
        assertEquals(150.0, log.doubleValue("Power/Battery/TotalPower"), 1e-9, "power = total current x voltage");
        assertEquals(12.5, log.doubleValue("Power/Motors/TotalCurrent"), 1e-9, "motor total is the same sum");
        assertFalse(log.booleanValue("Power/Battery/PDHAvailable"),
                "PDHAvailable must be false on a PDH-less robot so the parser flags motor-only data");
    }

    @Test
    void pdhTotalWinsWhenAvailable() {
        RecordingTelemetryLog log = new RecordingTelemetryLog();
        PowerTelemetry telemetry = newTelemetry(log, 100.0);
        telemetry.registerMotor("Drivetrain", "FLDrive", () -> 10.0);

        telemetry.periodic();

        assertEquals(100.0, log.doubleValue("Power/Battery/TotalCurrent"), 1e-9,
                "a live PDH total replaces the motor sum");
        assertEquals(10.0, log.doubleValue("Power/Motors/TotalCurrent"), 1e-9,
                "registered motor sum is still logged separately");
        assertTrue(log.booleanValue("Power/Battery/PDHAvailable"), "PDHAvailable true when PDH reports current");
    }

    @Test
    void subsystemAndMotorCurrentsAggregate() {
        RecordingTelemetryLog log = new RecordingTelemetryLog();
        PowerTelemetry telemetry = newTelemetry(log, null);
        telemetry.registerMotor("Drivetrain", "FLDrive", () -> 10.0);
        telemetry.registerMotor("Drivetrain", "FRDrive", () -> 20.0);
        telemetry.registerMotor("Intake", "Roller", () -> 5.0);

        telemetry.periodic();

        assertEquals(30.0, log.doubleValue("Power/Subsystem/Drivetrain/Current"), 1e-9,
                "subsystem current sums its motors");
        assertEquals(10.0, log.doubleValue("Power/Subsystem/Drivetrain/Motor/FLDrive/Current"), 1e-9,
                "per-motor current uses the schema path the parser reads");
        assertEquals(5.0, log.doubleValue("Power/Subsystem/Intake/Current"), 1e-9,
                "second subsystem is independent");
        assertEquals(35.0, log.doubleValue("Power/Battery/TotalCurrent"), 1e-9,
                "battery total sums across subsystems when motor-only");
    }

    @Test
    void negativeAndNonFiniteCurrentsClampToZero() {
        RecordingTelemetryLog log = new RecordingTelemetryLog();
        PowerTelemetry telemetry = newTelemetry(log, null);
        telemetry.registerMotor("Drivetrain", "FLDrive", () -> -7.0);
        telemetry.registerMotor("Drivetrain", "FRDrive", () -> Double.NaN);

        telemetry.periodic();

        assertEquals(0.0, log.doubleValue("Power/Subsystem/Drivetrain/Motor/FLDrive/Current"), 1e-9,
                "negative supply current is a sensor artifact, logged as 0");
        assertEquals(0.0, log.doubleValue("Power/Battery/TotalCurrent"), 1e-9,
                "NaN current must not poison the total");
    }

    @Test
    void logsStateAndMetadataKeysParserRequires() {
        RecordingTelemetryLog log = new RecordingTelemetryLog();
        PowerTelemetry telemetry = newTelemetry(log, null);

        telemetry.periodic();

        assertTrue(log.booleanValue("Power/State/Enabled"), "Enabled is a required parser key");
        assertTrue(log.booleanValue("Power/State/Teleop"), "teleop state propagates");
        assertEquals("Blue", log.values.get("Power/State/Alliance"), "alliance propagates");
        assertEquals(PowerConstants.SCHEMA_VERSION, log.longValue("Power/Meta/SchemaVersion"),
                "schema version matches PowerConstants");
        assertEquals(14, log.longValue("Power/Meta/MatchNumber"), "match number propagates for session naming");
        assertEquals("Qualification", log.values.get("Power/Meta/MatchType"), "match type propagates");
    }
}
