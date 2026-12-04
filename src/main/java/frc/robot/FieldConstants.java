package frc.robot;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;

/**
 * THE FIELD, in ONE place. Every part of the code that needs tag positions uses this
 * (ShotCalculator for the hub center, Vision for drawing seen tags and the field-size check).
 *
 * 2026 has two field versions with slightly different tag positions (about 1-2 cm):
 *   k2026RebuiltAndymark  <- current
 *   k2026RebuiltWelded
 * Your event tells you which one it uses.
 *
 * IMPORTANT: the Limelight must use the SAME version. In the Limelight web UI, pick the matching
 * 2026 field map (AndyMark), otherwise the robot pose and the hub position disagree.
 */
public final class FieldConstants {
    private FieldConstants() {}

    public static final AprilTagFieldLayout LAYOUT =
        AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);
}
