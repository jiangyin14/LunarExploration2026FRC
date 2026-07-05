package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Translation2d;

public final class FieldTargets {
  private static final AprilTagFieldLayout FIELD = VisionConstants.loadDefaultFieldLayout();
  public static final double FIELD_LENGTH_METERS = FIELD.getFieldLength();
  public static final double FIELD_WIDTH_METERS = FIELD.getFieldWidth();

  public static final Translation2d HUB =
      new Translation2d(FIELD_LENGTH_METERS / 2.0, FIELD_WIDTH_METERS / 2.0);
  public static final Translation2d OUTPOST =
      new Translation2d(FIELD_LENGTH_METERS * 0.25, FIELD_WIDTH_METERS / 2.0);
  public static final Translation2d TOWER =
      new Translation2d(FIELD_LENGTH_METERS * 0.75, FIELD_WIDTH_METERS / 2.0);

  private FieldTargets() {}
}
