package org.wpilib.math.util;

/**
 * Compatibility shim for the removed {@code org.wpilib.math.util.Units} helper.
 *
 * <p>PathPlanner and PhotonVision alpha releases still link against this
 * class. The build adds the shim to the robot's runtime classes.
 */
public final class Units {
    private Units() {}

    public static double inchesToMeters(double inches) {
        return inches * 0.0254;
    }

    public static double degreesToRadians(double degrees) {
        return degrees * Math.PI / 180.0;
    }

    public static double radiansToDegrees(double radians) {
        return radians * 180.0 / Math.PI;
    }
}
