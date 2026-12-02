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
 * <p>Scheme (matches Phoenix Tuner X): the 10s place is the module
 * (1 = rear left, 2 = front right, 3 = front left, 4 = rear right); the 1s
 * place is the function (1 = drive, 2 = steer, 3 = CANcoder).
 *
 * <p>Verify every value in Phoenix Tuner X before trusting it. See
 * {@code shared/robot/can_ids.md} in the context repo.
 */
public final class CanIds {

  private CanIds() {}

  // ── Bus names ──────────────────────────────────────────────────────────

  /** CTRE CANivore carrying the swerve modules and the Pigeon 2. */
  public static final String CANIVORE_BUS = "ChassisBotCANivore";

  /** roboRIO native CAN bus. No devices use it on this robot. */
  public static final String RIO_CAN_BUS = "rio";

  // ── CANivore: swerve modules + IMU + LEDs ──────────────────────────────

  public static final int PIGEON = 1;

  public static final int FRONT_LEFT_DRIVE = 31;
  public static final int FRONT_LEFT_STEER = 32;
  public static final int FRONT_LEFT_ENCODER = 33;

  public static final int FRONT_RIGHT_DRIVE = 21;
  public static final int FRONT_RIGHT_STEER = 22;
  public static final int FRONT_RIGHT_ENCODER = 23;

  public static final int BACK_LEFT_DRIVE = 11;
  public static final int BACK_LEFT_STEER = 12;
  public static final int BACK_LEFT_ENCODER = 13;

  public static final int BACK_RIGHT_DRIVE = 41;
  public static final int BACK_RIGHT_STEER = 42;
  public static final int BACK_RIGHT_ENCODER = 43;

  /** CTRE CANdle. Shares the swerve CANivore bus (confirmed in Tuner X). */
  public static final int CANDLE = 2;
}
