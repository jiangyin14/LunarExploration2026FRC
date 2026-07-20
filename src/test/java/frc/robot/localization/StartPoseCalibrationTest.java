package frc.robot.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.localization.StartPoseCalibration.AutoStartPose;
import frc.robot.localization.StartPoseCalibration.Context;
import frc.robot.localization.StartPoseCalibration.Request;
import frc.robot.localization.StartPoseCalibration.Source;
import frc.robot.subsystems.vision.VisionSeedEstimate;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class StartPoseCalibrationTest {
  private static final double EPSILON = 1e-9;
  private static final Pose2d BLUE_AUTO_POSE =
      new Pose2d(2.0, 1.07, Rotation2d.kZero);

  @Test
  void bestPrefersCompatibleStableVision() {
    Pose2d visionPose = new Pose2d(2.08, 1.02, Rotation2d.fromDegrees(2.0));
    var decision =
        StartPoseCalibration.evaluate(
            Request.BEST,
            context(
                true,
                true,
                Alliance.Blue,
                Optional.of(new AutoStartPose("Right", BLUE_AUTO_POSE)),
                Optional.of(seed(visionPose))));

    assertTrue(decision.allowed());
    assertEquals(Source.VISION_MULTI_TAG, decision.source());
    assertEquals(visionPose, decision.pose());
  }

  @Test
  void bestFallsBackToAllianceAdjustedAutoPose() {
    AutoStartPose autoStart = new AutoStartPose("Right", BLUE_AUTO_POSE);
    var decision =
        StartPoseCalibration.evaluate(
            Request.BEST,
            context(true, true, Alliance.Red, Optional.of(autoStart), Optional.empty()));

    assertTrue(decision.allowed());
    assertEquals(Source.AUTO_FMS, decision.source());
    assertEquals(
        StartPoseCalibration.alliancePose(BLUE_AUTO_POSE, Alliance.Red), decision.pose());
  }

  @Test
  void inconsistentVisionIsRejectedAndAutoFallbackIsUsed() {
    Pose2d impossibleVision = new Pose2d(10.0, 7.0, Rotation2d.fromDegrees(150.0));
    var context =
        context(
            true,
            true,
            Alliance.Blue,
            Optional.of(new AutoStartPose("Right", BLUE_AUTO_POSE)),
            Optional.of(seed(impossibleVision)));

    var visionDecision = StartPoseCalibration.evaluate(Request.VISION, context);
    var bestDecision = StartPoseCalibration.evaluate(Request.BEST, context);

    assertFalse(visionDecision.allowed());
    assertTrue(bestDecision.allowed());
    assertEquals(Source.AUTO_FMS, bestDecision.source());
    assertEquals(BLUE_AUTO_POSE, bestDecision.pose());
  }

  @Test
  void enabledOrMovingRobotCannotResetPose() {
    var sourceContext =
        context(
            true,
            true,
            Alliance.Blue,
            Optional.of(new AutoStartPose("Right", BLUE_AUTO_POSE)),
            Optional.empty());

    assertFalse(
        StartPoseCalibration.evaluate(
                Request.AUTO_FMS,
                new Context(
                    false,
                    sourceContext.stationary(),
                    sourceContext.alliance(),
                    sourceContext.autoStart(),
                    sourceContext.visionSeed()))
            .allowed());
    assertFalse(
        StartPoseCalibration.evaluate(
                Request.AUTO_FMS,
                new Context(
                    sourceContext.resetAllowed(),
                    false,
                    sourceContext.alliance(),
                    sourceContext.autoStart(),
                    sourceContext.visionSeed()))
            .allowed());
  }

  @Test
  void selectedPathRequiresKnownAllianceEvenWithVision() {
    var context =
        new Context(
            true,
            true,
            Optional.empty(),
            Optional.of(new AutoStartPose("Right", BLUE_AUTO_POSE)),
            Optional.of(seed(BLUE_AUTO_POSE)));

    assertFalse(StartPoseCalibration.evaluate(Request.BEST, context).allowed());
  }

  @Test
  void stationaryThresholdChecksTranslationAndRotation() {
    assertTrue(StartPoseCalibration.isStationary(new ChassisSpeeds()));
    assertFalse(StartPoseCalibration.isStationary(new ChassisSpeeds(0.10, 0.0, 0.0)));
    assertFalse(
        StartPoseCalibration.isStationary(
            new ChassisSpeeds(0.0, 0.0, Math.toRadians(10.0))));
  }

  @Test
  void blueAlliancePoseIsUnchanged() {
    Pose2d result = StartPoseCalibration.alliancePose(BLUE_AUTO_POSE, Alliance.Blue);
    assertEquals(BLUE_AUTO_POSE.getX(), result.getX(), EPSILON);
    assertEquals(BLUE_AUTO_POSE.getY(), result.getY(), EPSILON);
    assertEquals(
        BLUE_AUTO_POSE.getRotation().getRadians(), result.getRotation().getRadians(), EPSILON);
  }

  private static Context context(
      boolean resetAllowed,
      boolean stationary,
      Alliance alliance,
      Optional<AutoStartPose> autoStart,
      Optional<VisionSeedEstimate> visionSeed) {
    return new Context(resetAllowed, stationary, Optional.of(alliance), autoStart, visionSeed);
  }

  private static VisionSeedEstimate seed(Pose2d pose) {
    return new VisionSeedEstimate(pose, 10.0, 8, 2, 0.03, 1.0, "cv1-front");
  }
}
