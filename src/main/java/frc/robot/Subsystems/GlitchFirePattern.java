// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.LEDReader;
import edu.wpi.first.wpilibj.LEDWriter;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.util.Color;
import java.util.Random;

/**
 * Team "Glitch" fire: a Fire2012 flame in a single team color, with a signature
 * glitch tear.
 *
 * <p>The heat simulation follows the FastLED Fire2012 algorithm that team 9496
 * Lynk ported for their 2026 CANdle fire (MIT). The ramp is black -&gt;
 * {@code primary} -&gt; white, so a green primary gives the team's white-and-green
 * flame and a red primary gives an unmistakable red one. Every so often a short
 * run of pixels "glitches" to white or black for a single frame, a nod to the
 * team name.
 *
 * <p>The simulation advances on its own frame timer, so it renders the same
 * regardless of how often the caller re-applies the pattern.
 */
public final class GlitchFirePattern implements LEDPattern {
  public static final double defaultFrameRate = 30.0;
  public static final double defaultSparking = 1.0;
  public static final double defaultCooling = 0.73;

  private final Color primary;
  private final double frameSeconds;
  private final double sparking;
  private final double cooling;
  private final double glitchChance;
  private final Random random = new Random();
  private final Timer frameTimer = new Timer();

  private int[] heat = new int[0];
  private int glitchStart = -1;
  private int glitchEnd = -1;
  private Color glitchColor = Color.kBlack;

  /**
   * Creates a team fire.
   *
   * @param primary the flame color the heat ramp passes through (for example green).
   * @param glitchChance probability per frame that a short pixel run glitches.
   */
  public GlitchFirePattern(Color primary, double glitchChance) {
    this(primary, defaultFrameRate, defaultSparking, defaultCooling, glitchChance);
  }

  GlitchFirePattern(
      Color primary, double frameRate, double sparking, double cooling, double glitchChance) {
    this.primary = primary;
    this.frameSeconds = 1.0 / frameRate;
    this.sparking = sparking;
    this.cooling = cooling;
    this.glitchChance = glitchChance;
    frameTimer.start();
  }

  @Override
  public void applyTo(LEDReader reader, LEDWriter writer) {
    int length = reader.getLength();
    if (heat.length != length) {
      heat = new int[length];
    }
    if (frameTimer.hasElapsed(frameSeconds)) {
      frameTimer.restart();
      advance();
    }
    for (int i = 0; i < length; i++) {
      if (glitchStart >= 0 && i >= glitchStart && i < glitchEnd) {
        writer.setLED(i, glitchColor);
      } else {
        writer.setLED(i, colorFor(heat[i]));
      }
    }
  }

  /** Advances one frame of the flame and rolls the glitch tear. */
  void advance() {
    int n = heat.length;
    if (n == 0) {
      return;
    }

    // Cool every cell a little, matching Fire2012's ((cooling * 10) / N) + 2.
    int coolMax = Math.max(2, (int) Math.round(cooling * 100.0 * 10.0 / n) + 2);
    for (int i = 0; i < n; i++) {
      heat[i] = Math.max(0, heat[i] - random.nextInt(coolMax));
    }

    // Heat drifts upward and diffuses into each cell's neighbors.
    for (int k = n - 1; k >= 2; k--) {
      heat[k] = (heat[k - 1] + heat[k - 2] + heat[k - 2]) / 3;
    }

    // Randomly ignite new sparks near the base of the strip.
    if (random.nextDouble() < sparking) {
      int y = random.nextInt(Math.max(1, Math.min(7, n)));
      heat[y] = Math.min(255, heat[y] + 160 + random.nextInt(96));
    }

    // Glitch tear: a short run flashes white or black for this frame.
    if (random.nextDouble() < glitchChance) {
      glitchStart = random.nextInt(n);
      glitchEnd = Math.min(n, glitchStart + 1 + random.nextInt(4));
      glitchColor = random.nextBoolean() ? Color.kWhite : Color.kBlack;
    } else {
      glitchStart = -1;
      glitchEnd = -1;
    }
  }

  /** Heat ramp across 0-255: black -&gt; primary -&gt; white. */
  Color colorFor(int heatLevel) {
    double t = Math.max(0, Math.min(255, heatLevel)) / 255.0;
    if (t < 0.5) {
      double u = t * 2.0;
      return new Color(primary.red * u, primary.green * u, primary.blue * u);
    }
    double u = (t - 0.5) * 2.0;
    return new Color(
        primary.red + (1.0 - primary.red) * u,
        primary.green + (1.0 - primary.green) * u,
        primary.blue + (1.0 - primary.blue) * u);
  }
}
