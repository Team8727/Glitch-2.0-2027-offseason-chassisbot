package frc.robot.Power;

import dev.doglog.DogLog;

/** {@link TelemetryLog} adapter backed by DogLog's WPILog writer. */
public final class DogLogTelemetryLog implements TelemetryLog {
    @Override
    public void logDouble(String path, double value, String unit) {
        DogLog.log(path, value, unit);
    }

    @Override
    public void logBoolean(String path, boolean value) {
        DogLog.log(path, value);
    }

    @Override
    public void logLong(String path, long value) {
        DogLog.log(path, value);
    }

    @Override
    public void logString(String path, String value) {
        DogLog.log(path, value);
    }
}
