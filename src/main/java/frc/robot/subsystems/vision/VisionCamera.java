package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Timer;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.targeting.PhotonTrackedTarget;

final class VisionCamera {
  private final CameraConfig config;
  private final PhotonCamera camera;
  private final PhotonPoseEstimator poseEstimator;
  private final AprilTagFieldLayout fieldLayout;
  private final List<VisionMeasurement> acceptedMeasurements = new ArrayList<>();
  private final List<Pose3d> rejectedPoses = new ArrayList<>();

  VisionCamera(CameraConfig config, AprilTagFieldLayout fieldLayout) {
    this.config = config;
    this.fieldLayout = fieldLayout;
    this.camera = new PhotonCamera(config.name());
    this.poseEstimator = new PhotonPoseEstimator(fieldLayout, config.robotToCamera());
  }

  CameraConfig config() {
    return config;
  }

  boolean isConnected() {
    return camera.isConnected();
  }

  List<VisionMeasurement> update(ChassisSpeeds robotSpeeds) {
    acceptedMeasurements.clear();
    rejectedPoses.clear();

    if (!config.enabled()) {
      return List.of();
    }

    double nowSeconds = Timer.getFPGATimestamp();
    for (var result : camera.getAllUnreadResults()) {
      Optional<EstimatedRobotPose> estimatedPose =
          poseEstimator
              .estimateCoprocMultiTagPose(result)
              .or(() -> poseEstimator.estimateLowestAmbiguityPose(result));
      estimatedPose
          .map(
              estimate ->
                  processEstimate(estimate, isMultiTagEstimate(estimate), robotSpeeds, nowSeconds))
          .ifPresent(
              processed -> {
                if (processed.accepted().isPresent()) {
                  acceptedMeasurements.add(processed.accepted().get());
                } else {
                  rejectedPoses.add(processed.pose());
                }
              });
    }

    return List.copyOf(acceptedMeasurements);
  }

  private static boolean isMultiTagEstimate(EstimatedRobotPose estimate) {
    return estimate.strategy == PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR
        || estimate.strategy == PoseStrategy.MULTI_TAG_PNP_ON_RIO;
  }

  List<Pose3d> getRejectedPoses() {
    return List.copyOf(rejectedPoses);
  }

  PhotonCameraSim createSim() {
    SimCameraProperties properties = new SimCameraProperties();
    properties.setCalibration(960, 720, edu.wpi.first.math.geometry.Rotation2d.fromDegrees(90));
    properties.setCalibError(0.35, 0.10);
    properties.setFPS(20);
    properties.setAvgLatencyMs(50);
    properties.setLatencyStdDevMs(15);
    return new PhotonCameraSim(camera, properties);
  }

  private ProcessedEstimate processEstimate(
      EstimatedRobotPose estimate,
      boolean multiTag,
      ChassisSpeeds robotSpeeds,
      double nowSeconds) {
    Pose3d robotPose = estimate.estimatedPose;
    int tagCount = estimate.targetsUsed.size();
    double ambiguity = getAmbiguity(estimate.targetsUsed, multiTag);
    double averageDistance = getAverageTagDistance(robotPose, estimate.targetsUsed);

    boolean valid =
        isFresh(nowSeconds, estimate.timestampSeconds)
            && isInsideField(robotPose, fieldLayout)
            && isHeightSane(robotPose)
            && hasUsableTagDistance(tagCount, averageDistance)
            && hasUsableAmbiguity(tagCount, ambiguity);

    if (!valid) {
      return new ProcessedEstimate(robotPose, Optional.empty());
    }

    Matrix<N3, N1> stdDevs =
        calculateStdDevs(tagCount, averageDistance, multiTag, robotSpeeds, config.stdDevScale());

    return new ProcessedEstimate(
        robotPose,
        Optional.of(
            new VisionMeasurement(
                config.name(),
                robotPose.toPose2d(),
                estimate.timestampSeconds,
                stdDevs,
                tagCount,
                averageDistance,
                ambiguity,
                multiTag,
                config.shouldFuse())));
  }

  private double getAverageTagDistance(Pose3d robotPose, List<PhotonTrackedTarget> targets) {
    if (targets.isEmpty()) {
      return Double.POSITIVE_INFINITY;
    }

    double totalDistance = 0.0;
    int validTagCount = 0;
    for (PhotonTrackedTarget target : targets) {
      var tagPose = fieldLayout.getTagPose(target.getFiducialId());
      if (tagPose.isEmpty()) {
        continue;
      }
      totalDistance += tagPose.get().getTranslation().getDistance(robotPose.getTranslation());
      validTagCount++;
    }

    if (validTagCount == 0) {
      return Double.POSITIVE_INFINITY;
    }
    return totalDistance / validTagCount;
  }

  private static double getAmbiguity(List<PhotonTrackedTarget> targets, boolean multiTag) {
    if (targets.isEmpty() || multiTag) {
      return -1.0;
    }
    return targets.stream().mapToDouble(PhotonTrackedTarget::getPoseAmbiguity).min().orElse(1.0);
  }

  static boolean isFresh(double nowSeconds, double timestampSeconds) {
    return nowSeconds - timestampSeconds <= VisionConstants.STALE_RESULT_SECONDS;
  }

  static boolean isInsideField(Pose3d pose, AprilTagFieldLayout fieldLayout) {
    return pose.getX() >= -VisionConstants.FIELD_MARGIN_METERS
        && pose.getX() <= fieldLayout.getFieldLength() + VisionConstants.FIELD_MARGIN_METERS
        && pose.getY() >= -VisionConstants.FIELD_MARGIN_METERS
        && pose.getY() <= fieldLayout.getFieldWidth() + VisionConstants.FIELD_MARGIN_METERS;
  }

  static boolean isHeightSane(Pose3d pose) {
    return Math.abs(pose.getZ()) <= VisionConstants.MAX_ABS_ROBOT_Z_METERS;
  }

  static boolean hasUsableAmbiguity(int tagCount, double ambiguity) {
    return tagCount > 1 || ambiguity < 0.0 || ambiguity <= VisionConstants.MAX_SINGLE_TAG_AMBIGUITY;
  }

  static boolean hasUsableTagDistance(int tagCount, double averageDistanceMeters) {
    if (!Double.isFinite(averageDistanceMeters)) {
      return false;
    }
    double maxDistance =
        tagCount > 1
            ? VisionConstants.MAX_MULTI_TAG_DISTANCE_METERS
            : VisionConstants.MAX_SINGLE_TAG_DISTANCE_METERS;
    return averageDistanceMeters <= maxDistance;
  }

  static Matrix<N3, N1> calculateStdDevs(
      int tagCount, double averageDistanceMeters, boolean multiTag, ChassisSpeeds robotSpeeds) {
    return calculateStdDevs(tagCount, averageDistanceMeters, multiTag, robotSpeeds, 1.0);
  }

  static Matrix<N3, N1> calculateStdDevs(
      int tagCount,
      double averageDistanceMeters,
      boolean multiTag,
      ChassisSpeeds robotSpeeds,
      double stdDevScale) {
    double tagCountFactor = Math.max(1.0, tagCount);
    double distanceScale = averageDistanceMeters * averageDistanceMeters;
    double linearSpeed =
        Math.hypot(robotSpeeds.vxMetersPerSecond, robotSpeeds.vyMetersPerSecond);
    double speedScale = 1.0 + 0.15 * linearSpeed + 0.25 * Math.abs(robotSpeeds.omegaRadiansPerSecond);

    double xyStdDev =
        MathUtil.clamp(
            0.04 * distanceScale / tagCountFactor * speedScale,
            VisionConstants.MIN_XY_STD_DEV,
            VisionConstants.MAX_XY_STD_DEV);

    double thetaStdDev =
        multiTag
            ? MathUtil.clamp(
                0.08 * distanceScale / tagCountFactor * speedScale,
                VisionConstants.MIN_THETA_STD_DEV,
                VisionConstants.MAX_THETA_STD_DEV)
            : VisionConstants.SINGLE_TAG_THETA_STD_DEV;

    return VecBuilder.fill(xyStdDev * stdDevScale, xyStdDev * stdDevScale, thetaStdDev * stdDevScale);
  }

  private record ProcessedEstimate(Pose3d pose, Optional<VisionMeasurement> accepted) {}
}
