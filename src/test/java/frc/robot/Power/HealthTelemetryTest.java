package frc.robot.Power;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import org.junit.jupiter.api.Test;

/**
 * Behavioral tests for health logging rates and key mapping: presence every
 * loop, sticky fault bits and CAN status on the slow tick only.
 */
class HealthTelemetryTest {

    @Test
    void logsDevicePresenceEveryLoop() {
        RecordingTelemetryLog log = new RecordingTelemetryLog();
        HealthTelemetry health = new HealthTelemetry(log);
        health.registerDevice("FLDrive", () -> new HealthTelemetry.DeviceReading(false, 4L));

        health.periodic();
        health.periodic();
        health.periodic();

        assertEquals(3, log.count("Health/Device/FLDrive/Present"),
                "presence is logged every loop so disconnect windows are timed finely");
        assertFalse(log.booleanValue("Health/Device/FLDrive/Present"), "absent device logs false");
    }

    @Test
    void logsStickyFaultBitsOnlyOnSlowTick() {
        RecordingTelemetryLog log = new RecordingTelemetryLog();
        HealthTelemetry health = new HealthTelemetry(log);
        health.registerDevice("FLDrive", () -> new HealthTelemetry.DeviceReading(true, 257L));

        for (int i = 0; i < HealthTelemetry.SLOW_TICK_PERIOD_LOOPS - 1; i++) {
            health.periodic();
        }
        assertEquals(0, log.count("Health/Device/FLDrive/StickyFaultBits"),
                "sticky bits are throttled: nothing before the slow tick, keeping CAN traffic bounded");

        health.periodic();
        assertEquals(1, log.count("Health/Device/FLDrive/StickyFaultBits"),
                "sticky bits logged exactly once on the slow tick");
        assertEquals(257L, log.longValue("Health/Device/FLDrive/StickyFaultBits"),
                "the raw Phoenix sticky fault bitfield is logged verbatim");
    }

    @Test
    void logsCanBusStatusOnSlowTickWithSchemaKeys() {
        RecordingTelemetryLog log = new RecordingTelemetryLog();
        HealthTelemetry health = new HealthTelemetry(log);
        health.registerCanBus(
                "ChassisBotCANivore",
                () -> new HealthTelemetry.CanReading(62.5, 3L, 1L, 41L, 7L));

        for (int i = 0; i < HealthTelemetry.SLOW_TICK_PERIOD_LOOPS; i++) {
            health.periodic();
        }

        String prefix = "Health/CAN/ChassisBotCANivore";
        assertEquals(62.5, log.doubleValue(prefix + "/BusUtilizationPercent"), 1e-9,
                "bus utilization logged in percent");
        assertEquals(3L, log.longValue(prefix + "/TxFullCount"), "TxFull counter propagates");
        assertEquals(1L, log.longValue(prefix + "/BusOffCount"), "BusOff counter propagates");
        assertEquals(41L, log.longValue(prefix + "/ReceiveErrorCount"), "REC propagates");
        assertEquals(7L, log.longValue(prefix + "/TransmitErrorCount"), "TEC propagates");
        assertEquals(1, log.count(prefix + "/BusUtilizationPercent"),
                "CAN status is sampled once per slow tick, not every loop");
    }

    @Test
    void canBusNotSampledBeforeSlowTick() {
        RecordingTelemetryLog log = new RecordingTelemetryLog();
        HealthTelemetry health = new HealthTelemetry(log);
        health.registerCanBus(
                "ChassisBotCANivore",
                () -> new HealthTelemetry.CanReading(10.0, 0L, 0L, 0L, 0L));

        health.periodic();

        assertEquals(0, log.count("Health/CAN/ChassisBotCANivore/BusUtilizationPercent"),
                "CANivore status reads are real bus transactions and must not run every loop");
    }
}
