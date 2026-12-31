package org.wpilib.vision.apriltag;

import org.wpilib.math.geometry.Pose3d;

/**
 * Minimal reimplementation of the removed WPILib AprilTag type.
 *
 * <p>WPILib 2027 moved field metadata to {@code org.wpilib.fields}, but the
 * PhotonLib 2027 alpha still links against {@code org.wpilib.vision.apriltag}.
 * This shim exists only so that prebuilt PhotonLib can resolve its field-tag
 * types; it mirrors the old public fields exactly.
 */
public final class AprilTag {
    public final int ID;
    public final Pose3d pose;

    public AprilTag(int ID, Pose3d pose) {
        this.ID = ID;
        this.pose = pose;
    }
}
