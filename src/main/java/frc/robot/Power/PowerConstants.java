package frc.robot.Power;

/**
 * Configuration for the robot-side power and health telemetry layer.
 *
 * <p>Schema version 2 adds the optional {@code Health/...} keys produced by
 * {@link HealthTelemetry} on top of the version 1 {@code Power/...} keys.
 * The Biocore-logs parser treats {@code Power/...} as required and
 * {@code Health/...} as optional, so version 1 logs remain parseable.
 * See {@code docs/power-health-logging.md} in this repo and
 * {@code docs/DATA_SCHEMA.md} in Team8727/Biocore-logs.
 */
public final class PowerConstants {
    private PowerConstants() {}

    /** Bump when the logged key schema changes. */
    public static final int SCHEMA_VERSION = 2;

    /**
     * PDH CAN ID, used only when {@link #USE_PDH} is true. The offseason
     * chassisbot has no PDH (see {@code frc.robot.CanIds}); the 2027
     * competition robot should set this from its own CanIds and flip
     * {@link #USE_PDH} on.
     */
    public static final int PDH_CAN_ID = 1;

    /**
     * Set false on a robot without a PDH/PDP. The logger then reports
     * {@code Power/Battery/PDHAvailable=false} and totals motor current
     * instead; the parser flags this as motor-only data quality.
     */
    public static final boolean USE_PDH = false;
}
