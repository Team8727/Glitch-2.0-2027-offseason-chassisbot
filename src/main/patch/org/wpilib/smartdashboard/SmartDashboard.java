package org.wpilib.smartdashboard;

import org.wpilib.util.sendable.Sendable;

/**
 * Compatibility shim for the removed {@code SmartDashboard} entry point still
 * referenced by the PhotonLib 2027 alpha simulation code.
 */
public final class SmartDashboard {
    private SmartDashboard() {}

    public static void putData(String key, Sendable data) {}
}
