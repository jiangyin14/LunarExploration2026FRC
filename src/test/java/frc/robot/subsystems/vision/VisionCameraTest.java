package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

class VisionCameraTest {
  private final AprilTagFieldLayout fieldLayout = VisionConstants.loadDefaultFieldLayout();

  @Test
  void defaultFieldLayoutLoadsAsRebuiltAndyMark() {
    assertEquals(FieldLayoutKind.REBUILT_ANDYMARK, VisionConstants.DEFAULT_FIELD_LAYOUT);
    assertTrue(fieldLayout.getFieldLength() > 0.0);
    assertTrue(fieldLayout.getFieldWidth() > 0.0);
  }

  @Test
  void rejectsStaleFrames() {
    assertTrue(VisionCamera.isFresh(10.0, 9.9));
    assertFalse(VisionCamera.isFresh(10.0, 9.0));
  }

  @Test
  void rejectsOutOfBoundsAndBadHeight() {
    assertTrue(VisionCamera.isInsideField(new Pose3d(1.0, 1.0, 0.0, Rotation3d.kZero), fieldLayout));
    assertFalse(
        VisionCamera.isInsideField(
            new Pose3d(fieldLayout.getFieldLength() + 2.0, 1.0, 0.0, Rotation3d.kZero),
            fieldLayout));
    assertFalse(VisionCamera.isHeightSane(new Pose3d(1.0, 1.0, 0.5, Rotation3d.kZero)));
  }

  @Test
  void rejectsAmbiguousOrFarSingleTagMeasurements() {
    assertFalse(VisionCamera.hasUsableAmbiguity(1, 0.9));
    assertTrue(VisionCamera.hasUsableAmbiguity(1, 0.1));
    assertTrue(VisionCamera.hasUsableAmbiguity(2, 0.9));

    assertFalse(VisionCamera.hasUsableTagDistance(1, 8.0));
    assertTrue(VisionCamera.hasUsableTagDistance(2, 5.0));
  }

  @Test
  void multiTagStdDevIsTighterThanSingleTagTheta() {
    var speeds = new ChassisSpeeds(1.0, 0.0, 0.5);
    var single = VisionCamera.calculateStdDevs(1, 2.0, false, speeds);
    var multi = VisionCamera.calculateStdDevs(2, 2.0, true, speeds);

    assertTrue(multi.get(0, 0) < single.get(0, 0));
    assertTrue(multi.get(2, 0) < single.get(2, 0));
  }
}
