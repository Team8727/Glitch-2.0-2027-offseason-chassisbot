package org.wpilib.vision.apriltag;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;

/**
 * Adapter that exposes the WPILib 2027 {@link Field} through the removed
 * {@code AprilTagFieldLayout} API that PhotonLib 2027 alpha still requires.
 *
 * <p>Only the members PhotonLib actually calls are provided: tag poses, the tag
 * list, and the field origin.
 */
public final class AprilTagFieldLayout {
    private final Field m_field;

    public AprilTagFieldLayout(Field field) {
        m_field = field;
    }

    /** Loads the default field as an AprilTag layout; provided for PhotonLib's defaults. */
    public static AprilTagFieldLayout loadField(AprilTagFields field) {
        return new AprilTagFieldLayout(Field.loadField(Fields.DEFAULT_FIELD));
    }

    /** The tags on the field, in the legacy {@link AprilTag} form PhotonLib expects. */
    public List<AprilTag> getTags() {
        List<AprilTag> tags = new ArrayList<>();
        for (FieldTag tag : m_field.getTags()) {
            tags.add(new AprilTag(tag.getID(), tag.getPose()));
        }
        return tags;
    }

    /** The pose of the tag with the given ID, if present. */
    public Optional<Pose3d> getTagPose(int id) {
        return m_field.getTagPose(id);
    }

    /** The origin pose of the field. */
    public Pose3d getOrigin() {
        return m_field.getOrigin();
    }
}
