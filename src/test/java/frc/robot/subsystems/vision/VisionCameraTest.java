package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.ArrayList;
import java.util.List;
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
  void defaultFieldLayoutMatchesPhotonVision2026Layout() {
    assertEquals(16.518, fieldLayout.getFieldLength(), 0.001);
    assertEquals(8.043, fieldLayout.getFieldWidth(), 0.001);
    assertEquals(32, fieldLayout.getTags().size());
  }

  @Test
  void cameraConfigsDefaultToCv1FrontShadowValidation() {
    CameraConfig[] configs = VisionConstants.CAMERA_CONFIGS;

    assertEquals(4, configs.length);
    assertEquals(VisionConstants.CV1_FRONT_NAME, configs[0].name());
    assertEquals("http://10.99.99.101:1182/stream.mjpg", configs[0].driverStreamUrl());
    assertEquals(VisionCameraRole.CV1_FRONT, configs[0].role());
    assertTrue(configs[0].enabled());
    assertFalse(configs[0].fusionEnabled());
    assertFalse(configs[0].shouldFuse());

    assertArrayEquals(
        new VisionCameraRole[] {
          VisionCameraRole.CV1_FRONT,
          VisionCameraRole.CV1_REAR,
          VisionCameraRole.CV2_FRONT_DOWN,
          VisionCameraRole.CV2_REAR_DOWN
        },
        new VisionCameraRole[] {
          configs[0].role(), configs[1].role(), configs[2].role(), configs[3].role()
        });

    assertEquals(1, java.util.Arrays.stream(configs).filter(CameraConfig::enabled).count());
    for (int i = 1; i < configs.length; i++) {
      assertFalse(configs[i].enabled());
      assertFalse(configs[i].fusionEnabled());
      assertFalse(configs[i].shouldFuse());
    }
  }

  @Test
  void coprocessorConfigsTrackPhotonVisionHosts() {
    VisionCoprocessorConfig[] configs = VisionConstants.COPROCESSOR_CONFIGS;

    assertEquals(2, configs.length);
    assertEquals(VisionConstants.CV1_LABEL, configs[0].label());
    assertEquals("LunarExploration-CV1", configs[0].hostname());
    assertEquals("10.99.99.101", configs[0].ipAddress());
    assertEquals("http://10.99.99.101:5800/", configs[0].webUrl());

    assertEquals(VisionConstants.CV2_LABEL, configs[1].label());
    assertEquals("LunarExploration-CV2", configs[1].hostname());
    assertEquals("10.99.99.102", configs[1].ipAddress());
    assertEquals("http://10.99.99.102:5800/", configs[1].webUrl());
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

  @Test
  void stableMultiFrameMultiTagHistoryProducesSeed() {
    List<VisionMeasurement> measurements = new ArrayList<>();
    for (int i = 0; i < VisionConstants.MIN_SEED_SAMPLES; i++) {
      measurements.add(
          measurement(
              new Pose2d(
                  2.0 + i * 0.005,
                  3.0 - i * 0.004,
                  Rotation2d.fromDegrees(10.0 + i * 0.1)),
              9.8 + i * 0.02,
              true,
              2));
    }

    var seed = VisionSubsystem.calculateStableSeedEstimate(measurements, 10.0);

    assertTrue(seed.isPresent());
    assertEquals(VisionConstants.MIN_SEED_SAMPLES, seed.get().sampleCount());
    assertEquals(2, seed.get().minimumTagCount());
    assertTrue(seed.get().maxTranslationSpreadMeters() < 0.05);
    assertTrue(seed.get().maxHeadingSpreadDegrees() < 1.0);
  }

  @Test
  void seedRejectsSingleTagOrDispersedHistory() {
    List<VisionMeasurement> singleTagMeasurements = new ArrayList<>();
    List<VisionMeasurement> dispersedMeasurements = new ArrayList<>();
    for (int i = 0; i < VisionConstants.MIN_SEED_SAMPLES; i++) {
      singleTagMeasurements.add(
          measurement(new Pose2d(2.0, 3.0, Rotation2d.kZero), 9.9, false, 1));
      dispersedMeasurements.add(
          measurement(
              new Pose2d(2.0 + i * 0.3, 3.0, Rotation2d.fromDegrees(i * 12.0)),
              9.9,
              true,
              2));
    }

    assertTrue(
        VisionSubsystem.calculateStableSeedEstimate(singleTagMeasurements, 10.0).isEmpty());
    assertTrue(
        VisionSubsystem.calculateStableSeedEstimate(dispersedMeasurements, 10.0).isEmpty());
  }

  private static VisionMeasurement measurement(
      Pose2d pose, double timestampSeconds, boolean multiTag, int tagCount) {
    return new VisionMeasurement(
        "cv1-front",
        pose,
        timestampSeconds,
        VecBuilder.fill(0.05, 0.05, 0.08),
        tagCount,
        2.0,
        multiTag ? -1.0 : 0.05,
        multiTag,
        false);
  }
}
