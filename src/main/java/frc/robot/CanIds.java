package frc.robot;

/**
 * Single source of truth for every CAN device ID and bus name on the offseason
 * chassisbot.
 *
 * <p>This robot is drive-only: four swerve modules, the Pigeon 2, and the
 * CANdle. There is no intake, indexer, or shooter here. Mechanism IDs belong to
 * the 2026 competition robot repo, not this one.
 *
 * <p>Why this exists: IDs used to be scattered across {@code TunerConstants},
 * the LED subsystems, and the drivetrain. Add a device here first, then
 * reference it from the subsystem.
 *
 * <p>Scheme: the 10s place is the module (1 = front left, 2 = front right,
 * 3 = back left, 4 = back right); the 1s place is the function (1 = steer,
 * 2 = drive, 3 = CANcoder).
 *
 * <p>Verify every value in Phoenix Tuner X before trusting it. See
 * {@code shared/robot/can_ids.md} in the context repo.
 */
public final class CanIds {

  private CanIds() {}

  // ── Bus names ──────────────────────────────────────────────────────────

  /** CTRE CANivore carrying the swerve modules and the Pigeon 2. */
  public static final String CANIVORE_BUS = "Swerve Drive";

  /** roboRIO native CAN bus. The CANdle is on this bus, not the CANivore. */
  public static final String RIO_CAN_BUS = "rio";

  // ── CANivore: swerve modules + IMU ─────────────────────────────────────

  public static final int PIGEON = 2;

  public static final int FRONT_LEFT_STEER = 11;
  public static final int FRONT_LEFT_DRIVE = 12;
  public static final int FRONT_LEFT_ENCODER = 13;

  public static final int FRONT_RIGHT_STEER = 21;
  public static final int FRONT_RIGHT_DRIVE = 22;
  public static final int FRONT_RIGHT_ENCODER = 23;

  public static final int BACK_LEFT_STEER = 31;
  public static final int BACK_LEFT_DRIVE = 32;
  public static final int BACK_LEFT_ENCODER = 33;

  public static final int BACK_RIGHT_STEER = 41;
  public static final int BACK_RIGHT_DRIVE = 42;
  public static final int BACK_RIGHT_ENCODER = 43;

  // ── roboRIO native CAN: LEDs ───────────────────────────────────────────

  /** CTRE CANdle. Confirmed on the 2026 robot and on native CAN, not the CANivore. */
  public static final int CANDLE = 49;
}
