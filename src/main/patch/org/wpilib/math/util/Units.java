package org.wpilib.math.util;

/**
 * Compatibility shim for the removed {@code org.wpilib.math.util.Units} helper.
 *
 * <p>WPILib 2027 moved these conversions out of {@code math.util}, but the
 * PathPlanner 2027 alpha still links against {@code Units.degreesToRadians}.
 * This class is compiled into the {@code wpilib.math} module via
 * {@code --patch-module} (see build.gradle) so that prebuilt PathPlanner can
 * resolve that call without a split package.
 */
public final class Units {
    private Units() {}

    public static double degreesToRadians(double degrees) {
        return degrees * Math.PI / 180.0;
    }

    public static double radiansToDegrees(double radians) {
        return radians * 180.0 / Math.PI;
    }

    public static double inchesToMeters(double inches) {
        return inches * 0.0254;
    }

    public static double metersToInches(double meters) {
        return meters / 0.0254;
    }

    public static double feetToMeters(double feet) {
        return feet * 0.3048;
    }

    public static double metersToFeet(double meters) {
        return meters / 0.3048;
    }

    public static double poundsToKilograms(double pounds) {
        return pounds * 0.45359237;
    }

    public static double kilogramsToPounds(double kilograms) {
        return kilograms / 0.45359237;
    }
}
