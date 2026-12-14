package frc.robot.Power;

/**
 * Sink for typed telemetry samples. Production logs through {@link DogLog}
 * (see {@link DogLogTelemetryLog}); tests substitute a recording fake so the
 * power/health policy can be verified without a robot or a DataLog file.
 *
 * <p>Paths are relative to the DogLog {@code /Robot} table, e.g.
 * {@code Power/Battery/Voltage} is stored as {@code Robot/Power/Battery/Voltage}
 * in the WPILog. The Biocore-logs parser strips that prefix.
 */
public interface TelemetryLog {
    void logDouble(String path, double value, String unit);

    void logBoolean(String path, boolean value);

    void logLong(String path, long value);

    void logString(String path, String value);
}
