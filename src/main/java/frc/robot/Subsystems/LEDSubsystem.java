// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import frc.robot.CanIds;

import com.ctre.phoenix6.signals.StripTypeValue;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.util.Color;

import static edu.wpi.first.units.Units.Percent;
import static edu.wpi.first.units.Units.Second;

/**
 * Team LED subsystem for the offseason chassisbot.
 *
 * <p>Drives the CTRE CANdle with the team's green-and-white "Glitch" fire and
 * signals robot state with colors, the way top teams do: idle and teleop show the
 * team fire, autonomous shows solid green, a lost vision stream shows a red fire,
 * a low battery shows an amber fire, and a fault shows a magenta fire. The strip
 * is a single continuous section, so all of the tunable values live in one block
 * for easy on-bench adjustment.
 */
public class LEDSubsystem extends CandleLEDs {

  // ---------- Tunable constants ----------

  /** CAN device ID of the CANdle. */
  public static final int CANDLE_ID = CanIds.CANDLE;

  /** Number of LEDs wired to the CANdle's 5V output. */
  public static final int LED_COUNT = 66;

  /** Global brightness applied by the CANdle. Keep moderate for the shop. */
  public static final double BRIGHTNESS_SCALAR = 0.7;

  /** RGB channel order of the physical strip (WS2812B is GRB). */
  public static final StripTypeValue STRIP_TYPE = StripTypeValue.GRB;

  /** Enabled below this voltage, the strip shows the amber low-battery fire. */
  public static final double LOW_BATTERY_VOLTS = 11.5;

  /** Per-frame chance of a glitch tear. Equal for the idle and teleop fires. */
  public static final double GLITCH_CHANCE = 0.10;

  // ---------- Team colors ----------

  /** Team green, the body of the idle and teleop fire. */
  public static final Color TEAM_GREEN = Color.kGreen;

  /** Autonomous green, shown solid while autonomous is running. */
  public static final Color AUTON_GREEN = Color.kGreen;

  /** Vision-lost red. */
  public static final Color VISION_RED = Color.kRed;

  /** Low-battery amber. */
  public static final Color LOW_BATTERY_AMBER = new Color(1.0, 0.55, 0.0);

  /** Fault magenta. */
  public static final Color FAULT_MAGENTA = new Color(1.0, 0.0, 0.5);

  /** Robot states the strip can signal. */
  public enum Mode {
    IDLE,
    AUTONOMOUS,
    TELEOP,
    VISION_DOWN,
    LOW_BATTERY,
    FAULT
  }

  // ---------- Patterns ----------

  /** Team green-and-white fire for idle, with the same glitch rate as teleop. */
  public final LEDPattern idleFire = new GlitchFirePattern(TEAM_GREEN, GLITCH_CHANCE);

  /** Team green-and-white fire for teleop. */
  public final LEDPattern teleopFire = new GlitchFirePattern(TEAM_GREEN, GLITCH_CHANCE);

  /** Solid autonomous green. */
  public final LEDPattern autonPattern = LEDPattern.solid(AUTON_GREEN);

  /** Red fire shown when the vision stream is lost. */
  public final LEDPattern visionDownFire = new GlitchFirePattern(VISION_RED, GLITCH_CHANCE);

  /** Amber fire shown on a low battery. */
  public final LEDPattern lowBatteryFire = new GlitchFirePattern(LOW_BATTERY_AMBER, GLITCH_CHANCE);

  /** Magenta fire shown on a fault. */
  public final LEDPattern faultFire = new GlitchFirePattern(FAULT_MAGENTA, GLITCH_CHANCE);

  /** Scrolling white scan used to verify pixel order on the bench. */
  public final LEDPattern whiteScan =
      LEDPattern.solid(Color.kWhite).scrollAtRelativeSpeed(Percent.per(Second).of(100));

  private static LEDSubsystem instance;

  private Mode mode = Mode.IDLE;

  /**
   * Creates the LED subsystem on the CANdle. Prefer {@link #getInstance()} so robot
   * code and commands all share the same instance.
   */
  public LEDSubsystem() {
    super(CANDLE_ID, LED_COUNT, BRIGHTNESS_SCALAR, STRIP_TYPE);
  }

  /** Constructs the production LED behavior with controllable hardware and time for tests. */
  LEDSubsystem(LedOutput output, java.util.function.LongSupplier clockMicroseconds,
      java.util.function.Consumer<String> reportError) {
    super(LED_COUNT, output, clockMicroseconds, reportError);
  }

  /** Returns the shared LED subsystem instance. */
  public static LEDSubsystem getInstance() {
    if (instance == null) {
      instance = new LEDSubsystem();
    }
    return instance;
  }

  /** Returns the pattern a mode should display. */
  public LEDPattern patternFor(Mode mode) {
    return switch (mode) {
      case IDLE -> idleFire;
      case AUTONOMOUS -> autonPattern;
      case TELEOP -> teleopFire;
      case VISION_DOWN -> visionDownFire;
      case LOW_BATTERY -> lowBatteryFire;
      case FAULT -> faultFire;
    };
  }

  /**
   * Displays the pattern for the given mode, replacing any active override. Called
   * from the robot only on a mode change so a temporary override is not cleared
   * every loop.
   *
   * @param mode The robot state to display.
   */
  public void setMode(Mode mode) {
    this.mode = mode;
    LEDPattern pattern = patternFor(mode);
    strip.setBase(pattern);
    strip.setPattern(pattern);
  }

  /** Returns the mode most recently passed to {@link #setMode}. */
  public Mode getMode() {
    return mode;
  }

  /**
   * Chooses the display mode from robot conditions. A disabled robot idles; an
   * enabled robot warns on a low battery, then on a lost vision stream, otherwise
   * it runs autonomous when appropriate and teleop otherwise.
   *
   * @param disabled Whether the robot is disabled.
   * @param autonomous Whether the robot is in autonomous.
   * @param visionActive Whether a fresh vision measurement is arriving.
   * @param batteryVolts Current battery voltage.
   * @return The mode to display.
   */
  public static Mode resolveMode(
      boolean disabled, boolean autonomous, boolean visionActive, double batteryVolts) {
    if (disabled) {
      return Mode.IDLE;
    }
    if (batteryVolts < LOW_BATTERY_VOLTS) {
      return Mode.LOW_BATTERY;
    }
    if (!visionActive) {
      return Mode.VISION_DOWN;
    }
    return autonomous ? Mode.AUTONOMOUS : Mode.TELEOP;
  }

  /** Forces the fault indication until the next mode change. */
  public void triggerFault() {
    setMode(Mode.FAULT);
  }

  /**
   * Test mode: runs a scrolling white scan for ten seconds so the driver can verify
   * pixel order, then reverts to the base pattern.
   */
  public void testInit() {
    strip.setPattern(whiteScan, 10.0);
  }

  /**
   * Temporarily overrides the strip pattern indefinitely, ignoring the mode base.
   *
   * @param pattern The pattern to display.
   */
  public void setOverride(LEDPattern pattern) {
    strip.setPattern(pattern);
  }

  /**
   * Temporarily overrides the strip pattern for a duration, after which the strip
   * returns to the mode base pattern.
   *
   * @param pattern The pattern to display.
   * @param seconds How long to display it before reverting to the base.
   */
  public void setOverride(LEDPattern pattern, double seconds) {
    strip.setPattern(pattern, seconds);
  }

  /** Clears any override and returns the strip to the mode base pattern. */
  public void clearOverride() {
    strip.setPattern(strip.getBasePattern());
  }
}
