package frc.robot.Power;

import java.util.LinkedHashMap;
import java.util.Map;

/** Test fake: records the last value and write count per telemetry path. */
final class RecordingTelemetryLog implements TelemetryLog {
    final Map<String, Object> values = new LinkedHashMap<>();
    final Map<String, Integer> counts = new LinkedHashMap<>();

    @Override
    public void logDouble(String path, double value, String unit) {
        record(path, value);
    }

    @Override
    public void logBoolean(String path, boolean value) {
        record(path, value);
    }

    @Override
    public void logLong(String path, long value) {
        record(path, value);
    }

    @Override
    public void logString(String path, String value) {
        record(path, value);
    }

    private void record(String path, Object value) {
        values.put(path, value);
        counts.merge(path, 1, Integer::sum);
    }

    double doubleValue(String path) {
        return (Double) values.get(path);
    }

    boolean booleanValue(String path) {
        return (Boolean) values.get(path);
    }

    long longValue(String path) {
        return (Long) values.get(path);
    }

    int count(String path) {
        return counts.getOrDefault(path, 0);
    }
}
