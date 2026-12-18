package frc.robot.Subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.robot.Subsystems.LEDSubsystem.Mode;
import org.junit.jupiter.api.DisplayName;
import org.junit.jupiter.api.Test;

/**
 * Behavioral tests for {@link LEDSubsystem#resolveMode}. These prove the strip's
 * event colors follow robot conditions: a disabled robot idles, a low battery and
 * a lost vision stream warn, and an enabled robot selects autonomous green or the
 * teleop fire. They do not prove the strip lights; that still needs hardware.
 */
class LedModeResolutionTest {

  @Test
  @DisplayName("Disabled wins over every other condition and idles")
  void disabledIdles() {
    assertEquals(
        Mode.IDLE,
        LEDSubsystem.resolveMode(true, true, false, 8.0),
        "a disabled robot must idle even while low and blind");
  }

  @Test
  @DisplayName("A low battery shows the amber warning before anything else")
  void lowBatteryBeatsVision() {
    assertEquals(
        Mode.LOW_BATTERY,
        LEDSubsystem.resolveMode(false, false, false, 10.5),
        "an enabled robot under the voltage floor must warn regardless of vision");
  }

  @Test
  @DisplayName("A lost vision stream shows red while enabled")
  void visionDownIsRed() {
    assertEquals(
        Mode.VISION_DOWN,
        LEDSubsystem.resolveMode(false, true, false, 12.4),
        "vision down during autonomous must show red, not autonomous green");
  }

  @Test
  @DisplayName("Autonomous and teleop with vision show green and the team fire")
  void nominalModes() {
    assertEquals(
        Mode.AUTONOMOUS,
        LEDSubsystem.resolveMode(false, true, true, 12.4),
        "autonomous with vision should show autonomous green");
    assertEquals(
        Mode.TELEOP,
        LEDSubsystem.resolveMode(false, false, true, 12.4),
        "teleop with vision should show the teleop fire");
  }

  @Test
  @DisplayName("The low battery threshold is inclusive at its boundary")
  void thresholdBoundary() {
    assertEquals(
        Mode.LOW_BATTERY,
        LEDSubsystem.resolveMode(false, false, true, LEDSubsystem.LOW_BATTERY_VOLTS - 0.01),
        "just under the floor warns");
    assertEquals(
        Mode.TELEOP,
        LEDSubsystem.resolveMode(false, false, true, LEDSubsystem.LOW_BATTERY_VOLTS),
        "exactly at the floor is treated as healthy");
  }
}
