package org.wpilib.driverstation;

/**
 * Compatibility shim for the moved {@code org.wpilib.driverstation.Alert} type
 * that the PhotonLib 2027 alpha still links against.
 *
 * <p>WPILib 2027 moved driver alerts to {@code org.wpilib.util.Alert}. This
 * shim keeps the old shape so prebuilt PhotonLib can create its camera alerts.
 */
public class Alert {
    /** Alert severity levels, mirroring the legacy type. */
    public enum Level {
        LOW,
        MEDIUM,
        HIGH
    }

    public Alert(String group, String text, Level level) {}

    public void set(boolean active) {}

    public void setText(String text) {}
}
