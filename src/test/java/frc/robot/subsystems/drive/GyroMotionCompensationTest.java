package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.robot.constants.CanIdConstants;
import org.junit.jupiter.api.Test;

class GyroMotionCompensationTest {
  @Test
  void storesMeasuredPigeonTranslationOffsetInMeters() {
    assertEquals(0, CanIdConstants.PIGEON);
    assertEquals(-0.070, GyroMotionCompensation.PIGEON_X_OFFSET_METERS, 1.0e-9);
    assertEquals(-0.270, GyroMotionCompensation.PIGEON_Y_OFFSET_METERS, 1.0e-9);
    assertEquals(
        GyroMotionCompensation.PIGEON_X_OFFSET_METERS,
        GyroMotionCompensation.PIGEON_TRANSLATION_FROM_ROBOT_CENTER.getX(),
        1.0e-9);
    assertEquals(
        GyroMotionCompensation.PIGEON_Y_OFFSET_METERS,
        GyroMotionCompensation.PIGEON_TRANSLATION_FROM_ROBOT_CENTER.getY(),
        1.0e-9);
  }
}
