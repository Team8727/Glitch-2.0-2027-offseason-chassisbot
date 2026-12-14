package frc.robot.Power;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.Supplier;

/**
 * Device/CAN health telemetry for post-match fault analysis.
 *
 * <p>Logs the optional schema-v2 {@code Health/...} keys the Biocore-logs
 * parser turns into disconnect windows, sticky-fault summaries, and CAN bus
 * counter deltas. This class is vendor-free policy: Phoenix device reads
 * happen in the adapter that builds the suppliers (RobotContainer), so tests
 * drive it with fakes. See {@code docs/power-health-logging.md}.
 *
 * <p>Logging rates: device presence every loop (cheap local check, and the
 * post-match parser needs the resolution to time a disconnect), sticky fault
 * bits and CAN bus status every {@link #SLOW_TICK_PERIOD_LOOPS} loops
 * (100 ms at the default 20 ms loop) because the CANivore status read is a
 * real bus transaction. Sticky bits only ever accumulate within a boot, so
 * 10 Hz loses nothing.
 */
public final class HealthTelemetry {

    /** One device sample: last-seen presence plus the Phoenix sticky fault bitfield. */
    public record DeviceReading(boolean present, long stickyFaultBits) {}

    /** One CAN bus sample. Utilization is percent (0-100); counters are cumulative. */
    public record CanReading(
            double utilizationPercent,
            long txFullCount,
            long busOffCount,
            long receiveErrorCount,
            long transmitErrorCount) {}

    /** Loops between sticky-fault/CAN-status samples. 5 loops = 100 ms at 20 ms. */
    static final int SLOW_TICK_PERIOD_LOOPS = 5;

    private final TelemetryLog log;
    private final Map<String, Supplier<DeviceReading>> devices = new LinkedHashMap<>();
    private final Map<String, Supplier<CanReading>> buses = new LinkedHashMap<>();
    private int loopCount;

    public HealthTelemetry(TelemetryLog log) {
        this.log = log;
    }

    /** Registers a device, e.g. {@code FLDrive}, {@code FLSteer}, {@code FLENC}, {@code Pigeon}. */
    public void registerDevice(String name, Supplier<DeviceReading> reading) {
        devices.put(name, reading);
    }

    /** Registers a CAN bus by its Phoenix bus name, e.g. {@code ChassisBotCANivore}. */
    public void registerCanBus(String name, Supplier<CanReading> reading) {
        buses.put(name, reading);
    }

    /** Logs all health samples. Call once per robot loop. */
    public void periodic() {
        loopCount++;
        boolean slowTick = loopCount % SLOW_TICK_PERIOD_LOOPS == 0;

        for (Map.Entry<String, Supplier<DeviceReading>> entry : devices.entrySet()) {
            DeviceReading reading = entry.getValue().get();
            String prefix = "Health/Device/" + entry.getKey();
            log.logBoolean(prefix + "/Present", reading.present());
            if (slowTick) {
                log.logLong(prefix + "/StickyFaultBits", reading.stickyFaultBits());
            }
        }

        if (!slowTick) {
            return;
        }
        for (Map.Entry<String, Supplier<CanReading>> entry : buses.entrySet()) {
            CanReading reading = entry.getValue().get();
            String prefix = "Health/CAN/" + entry.getKey();
            log.logDouble(prefix + "/BusUtilizationPercent", reading.utilizationPercent(), "%");
            log.logLong(prefix + "/TxFullCount", reading.txFullCount());
            log.logLong(prefix + "/BusOffCount", reading.busOffCount());
            log.logLong(prefix + "/ReceiveErrorCount", reading.receiveErrorCount());
            log.logLong(prefix + "/TransmitErrorCount", reading.transmitErrorCount());
        }
    }
}
