package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;

public enum FieldLayoutKind {
  REBUILT_ANDYMARK(AprilTagFields.k2026RebuiltAndymark),
  REBUILT_WELDED(AprilTagFields.k2026RebuiltWelded);

  private final AprilTagFields field;

  FieldLayoutKind(AprilTagFields field) {
    this.field = field;
  }

  public AprilTagFieldLayout loadFieldLayout() {
    return AprilTagFieldLayout.loadField(field);
  }
}
