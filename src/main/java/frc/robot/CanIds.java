package frc.robot;

/**
 * Single source of truth for every CAN device ID and bus name on the robot.
 *
 * <p>Why this exists: IDs used to be scattered across {@code TunerConstants},
 * {@code IntakeRoller}, {@code Indexer}, {@code ShooterRoller}, and the LED
 * subsystems. That made it easy to ship two devices with the same ID, or to
 * change wiring without changing code. Add a device here first, then reference
 * it from the subsystem.
 *
 * <p>Scheme: the 10s place is the module (1 = front left, 2 = front right,
 * 3 = back left, 4 = back right); the 1s place is the function (1 = steer,
 * 2 = drive, 3 = CANcoder). This matches the 2026 competition robot and the
 * team's Phoenix Tuner X runbook.
 *
 * <p>Verify every value in Phoenix Tuner X before trusting it. See
 * {@code shared/robot/can_ids.md} in the context repo.
 */
public final class CanIds {

  private CanIds() {}

  // ── Bus names ──────────────────────────────────────────────────────────

  /** CTRE CANivore carrying the swerve modules and the Pigeon 2. */
  public static final String CANIVORE_BUS = "Swerve Drive";

  /** roboRIO native CAN bus (REV controllers and the CANdle). */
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

  // ── roboRIO native CAN: mechanisms + LEDs ──────────────────────────────

  /** CTRE CANdle. Confirmed on the 2026 robot and on native CAN, not the CANivore. */
  public static final int CANDLE = 49;

  public static final int INTAKE_ROLLER = 3;
  public static final int INDEXER_LEADER = 4;
  public static final int INDEXER_FOLLOWER = 5;
  public static final int SHOOTER_LEADER = 6;
  public static final int SHOOTER_FOLLOWER_1 = 7;
  public static final int SHOOTER_FOLLOWER_2 = 8;
  public static final int SHOOTER_FOLLOWER_3 = 9;
}
