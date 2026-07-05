package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Translation2d;

public final class GyroMotionCompensation {
  public static final double PIGEON_X_OFFSET_METERS = -0.070;
  public static final double PIGEON_Y_OFFSET_METERS = -0.270;
  public static final Translation2d PIGEON_TRANSLATION_FROM_ROBOT_CENTER =
      new Translation2d(PIGEON_X_OFFSET_METERS, PIGEON_Y_OFFSET_METERS);

  private GyroMotionCompensation() {}
}
