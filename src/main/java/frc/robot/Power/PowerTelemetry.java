package frc.robot.Power;

import dev.doglog.DogLog;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.RobotController;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Central power telemetry. Call {@link #periodic()} once per robot loop.
 *
 * <p>This is the Biocore-logs {@code PowerTelemetry} (schema version 1 keys)
 * adapted for this repo: instance-based instead of a singleton, all hardware
 * reads behind suppliers, and all writes behind a {@link TelemetryLog} so the
 * totals policy is unit-testable without a robot. Key names, units, and the
 * PDH-vs-motor total rule are unchanged from the upstream drop-in so the
 * parser contract in Team8727/Biocore-logs keeps working.
 *
 * <p>DogLog writes into the same WPILib {@code DataLogManager} WPILog under
 * {@code /Robot}, so these keys appear as {@code Robot/Power/...} in the log.
 */
public final class PowerTelemetry {

    /** Driver-station snapshot logged under {@code Power/State/...}. */
    public record StateSnapshot(
            boolean enabled,
            boolean autonomous,
            boolean teleop,
            boolean test,
            double matchTimeSeconds,
            String alliance) {}

    /** Match/robot metadata logged under {@code Power/Meta/...}. */
    public record MetaSnapshot(
            long teamNumber,
            String robotSerial,
            String eventName,
            long matchNumber,
            long replayNumber,
            String matchType) {}

    private final TelemetryLog log;
    private final DoubleSupplier batteryVoltage;
    private final DoubleSupplier pdhTotalCurrent;
    private final Supplier<StateSnapshot> stateSupplier;
    private final Supplier<MetaSnapshot> metaSupplier;
    private final Map<String, Map<String, DoubleSupplier>> motors = new LinkedHashMap<>();

    /**
     * @param pdhTotalCurrent total PDH/PDP current in amps, or {@code null}
     *     when this robot has no PDH (the offline chassisbot does not)
     */
    public PowerTelemetry(
            TelemetryLog log,
            DoubleSupplier batteryVoltage,
            DoubleSupplier pdhTotalCurrent,
            Supplier<StateSnapshot> stateSupplier,
            Supplier<MetaSnapshot> metaSupplier) {
        this.log = log;
        this.batteryVoltage = batteryVoltage;
        this.pdhTotalCurrent = pdhTotalCurrent;
        this.stateSupplier = stateSupplier;
        this.metaSupplier = metaSupplier;
    }

    /** Production wiring: WPILib statics, plus a PDH when {@link PowerConstants#USE_PDH}. */
    public static PowerTelemetry createDefault(TelemetryLog log) {
        DoubleSupplier pdhSupplier = null;
        if (PowerConstants.USE_PDH) {
            try {
                PowerDistribution pdh = new PowerDistribution(
                        PowerConstants.PDH_CAN_ID, PowerDistribution.ModuleType.kRev);
                DogLog.setPdh(pdh);
                pdhSupplier = pdh::getTotalCurrent;
            } catch (RuntimeException ex) {
                DriverStation.reportWarning(
                        "PowerTelemetry: PDH init failed, using motor-only current: "
                                + ex.getMessage(),
                        false);
            }
        }
        return new PowerTelemetry(
                log,
                RobotController::getBatteryVoltage,
                pdhSupplier,
                () -> new StateSnapshot(
                        DriverStation.isEnabled(),
                        DriverStation.isAutonomous(),
                        DriverStation.isTeleop(),
                        DriverStation.isTest(),
                        DriverStation.getMatchTime(),
                        DriverStation.getAlliance()
                                .map(alliance -> alliance.name())
                                .orElse("Unknown")),
                () -> new MetaSnapshot(
                        RobotController.getTeamNumber(),
                        RobotController.getSerialNumber(),
                        DriverStation.getEventName(),
                        DriverStation.getMatchNumber(),
                        DriverStation.getReplayNumber(),
                        DriverStation.getMatchType().name()));
    }

    /**
     * Registers a motor supply-current source.
     *
     * @param subsystem stable subsystem name, e.g. {@code Drivetrain}
     * @param motor stable motor name, e.g. {@code FLDrive}
     * @param supplyCurrentAmps supplier returning battery-side supply current in amps
     */
    public void registerMotor(String subsystem, String motor, DoubleSupplier supplyCurrentAmps) {
        motors.computeIfAbsent(subsystem, key -> new LinkedHashMap<>()).put(motor, supplyCurrentAmps);
    }

    /** Logs all power samples. Call once per robot loop. */
    public void periodic() {
        double voltage = batteryVoltage.getAsDouble();
        double pdhCurrent = pdhTotalCurrent != null ? safeCurrent(pdhTotalCurrent.getAsDouble()) : 0.0;
        boolean pdhAvailable = pdhTotalCurrent != null && pdhCurrent > 0.0;
        double motorTotalCurrent = 0.0;

        for (Map.Entry<String, Map<String, DoubleSupplier>> subsystemEntry : motors.entrySet()) {
            String subsystem = subsystemEntry.getKey();
            double subsystemCurrent = 0.0;
            for (Map.Entry<String, DoubleSupplier> motorEntry : subsystemEntry.getValue().entrySet()) {
                double current = safeCurrent(motorEntry.getValue().getAsDouble());
                motorTotalCurrent += current;
                subsystemCurrent += current;
                log.logDouble(
                        "Power/Subsystem/" + subsystem + "/Motor/" + motorEntry.getKey() + "/Current",
                        current,
                        "A");
            }
            log.logDouble("Power/Subsystem/" + subsystem + "/Current", subsystemCurrent, "A");
        }

        double totalCurrent = pdhAvailable ? pdhCurrent : motorTotalCurrent;
        log.logDouble("Power/Battery/Voltage", voltage, "V");
        log.logDouble("Power/Battery/TotalCurrent", totalCurrent, "A");
        log.logDouble("Power/Battery/TotalPower", totalCurrent * voltage, "W");
        log.logBoolean("Power/Battery/PDHAvailable", pdhAvailable);
        log.logDouble("Power/Motors/TotalCurrent", motorTotalCurrent, "A");

        StateSnapshot state = stateSupplier.get();
        log.logBoolean("Power/State/Enabled", state.enabled());
        log.logBoolean("Power/State/Autonomous", state.autonomous());
        log.logBoolean("Power/State/Teleop", state.teleop());
        log.logBoolean("Power/State/Test", state.test());
        log.logDouble("Power/State/MatchTime", state.matchTimeSeconds(), "s");
        log.logString("Power/State/Alliance", state.alliance());

        MetaSnapshot meta = metaSupplier.get();
        log.logLong("Power/Meta/SchemaVersion", PowerConstants.SCHEMA_VERSION);
        log.logLong("Power/Meta/TeamNumber", meta.teamNumber());
        log.logString("Power/Meta/RobotSerial", meta.robotSerial());
        log.logString("Power/Meta/EventName", meta.eventName());
        log.logLong("Power/Meta/MatchNumber", meta.matchNumber());
        log.logLong("Power/Meta/ReplayNumber", meta.replayNumber());
        log.logString("Power/Meta/MatchType", meta.matchType());
    }

    private static double safeCurrent(double current) {
        if (!Double.isFinite(current)) {
            return 0.0;
        }
        return Math.max(0.0, current);
    }
}
