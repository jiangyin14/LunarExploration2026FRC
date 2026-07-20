package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import java.util.stream.Collectors;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.VisionSystemSim;

public class VisionSubsystem extends SubsystemBase {
  private final Supplier<ChassisSpeeds> robotSpeedsSupplier;
  private final Supplier<Pose2d> robotPoseSupplier;
  private final AprilTagFieldLayout fieldLayout;
  private final List<VisionCamera> cameras = new ArrayList<>();
  private final List<VisionMeasurement> acceptedMeasurements = new ArrayList<>();
  private final List<Pose3d> rejectedPoses = new ArrayList<>();
  private final List<VisionMeasurement> seedHistory = new ArrayList<>();
  private final Field2d field = new Field2d();

  private VisionSystemSim visionSystemSim;

  public VisionSubsystem(
      Supplier<ChassisSpeeds> robotSpeedsSupplier, Supplier<Pose2d> robotPoseSupplier) {
    this.robotSpeedsSupplier = robotSpeedsSupplier;
    this.robotPoseSupplier = robotPoseSupplier;
    this.fieldLayout = VisionConstants.loadDefaultFieldLayout();
    PhotonCamera.setVersionCheckEnabled(false);

    for (CameraConfig config : VisionConstants.CAMERA_CONFIGS) {
      if (config.enabled()) {
        cameras.add(new VisionCamera(config, fieldLayout));
      }
    }

    if (RobotBase.isSimulation()) {
      visionSystemSim = new VisionSystemSim("LunarExplorationVision");
      visionSystemSim.addAprilTags(fieldLayout);
      for (VisionCamera camera : cameras) {
        PhotonCameraSim cameraSim = camera.createSim();
        cameraSim.enableDrawWireframe(true);
        visionSystemSim.addCamera(cameraSim, camera.config().robotToCamera());
      }
    }

    SmartDashboard.putData("Vision/Field", field);
    SmartDashboard.putString(
        "Vision/PhotonLibVersionCheck",
        "Disabled to keep Driver Station console readable; verify PhotonVision version in UI");
  }

  @Override
  public void periodic() {
    acceptedMeasurements.clear();
    rejectedPoses.clear();

    if (visionSystemSim != null) {
      visionSystemSim.update(robotPoseSupplier.get());
    }

    ChassisSpeeds speeds = robotSpeedsSupplier.get();
    for (VisionCamera camera : cameras) {
      acceptedMeasurements.addAll(camera.update(speeds));
      rejectedPoses.addAll(camera.getRejectedPoses());
      publishCameraTelemetry(camera.config(), camera.telemetry());
    }

    acceptedMeasurements.sort(VisionMeasurement.TIMESTAMP_SORTER);
    updateSeedHistory(Timer.getFPGATimestamp());
    updateDashboard();
  }

  public List<VisionMeasurement> getAcceptedMeasurements() {
    return List.copyOf(acceptedMeasurements);
  }

  public Optional<Pose2d> seedPoseIfStable() {
    return getStableSeedEstimate().map(VisionSeedEstimate::pose);
  }

  public Optional<VisionSeedEstimate> getStableSeedEstimate() {
    return calculateStableSeedEstimate(seedHistory, Timer.getFPGATimestamp());
  }

  public AprilTagFieldLayout getFieldLayout() {
    return fieldLayout;
  }

  private void updateDashboard() {
    Pose2d robotPose = robotPoseSupplier.get();
    field.setRobotPose(robotPose);
    field
        .getObject("VisionAccepted")
        .setPoses(acceptedMeasurements.stream().map(VisionMeasurement::pose).toArray(Pose2d[]::new));
    field
        .getObject("VisionRejected")
        .setPoses(rejectedPoses.stream().map(Pose3d::toPose2d).toArray(Pose2d[]::new));

    SmartDashboard.putNumber("Vision/AcceptedCount", acceptedMeasurements.size());
    SmartDashboard.putNumber("Vision/RejectedCount", rejectedPoses.size());
    SmartDashboard.putString("Vision/FieldLayout", VisionConstants.DEFAULT_FIELD_LAYOUT.name());

    Optional<VisionSeedEstimate> seedEstimate = getStableSeedEstimate();
    SmartDashboard.putBoolean("Vision/Seed/Stable", seedEstimate.isPresent());
    SmartDashboard.putNumber(
        "Vision/Seed/SampleCount", seedEstimate.map(VisionSeedEstimate::sampleCount).orElse(0));
    SmartDashboard.putNumber(
        "Vision/Seed/MinimumTagCount",
        seedEstimate.map(VisionSeedEstimate::minimumTagCount).orElse(0));
    SmartDashboard.putNumber(
        "Vision/Seed/MaxTranslationSpreadMeters",
        seedEstimate.map(VisionSeedEstimate::maxTranslationSpreadMeters).orElse(Double.NaN));
    SmartDashboard.putNumber(
        "Vision/Seed/MaxHeadingSpreadDegrees",
        seedEstimate.map(VisionSeedEstimate::maxHeadingSpreadDegrees).orElse(Double.NaN));
    SmartDashboard.putString(
        "Vision/Seed/CameraNames", seedEstimate.map(VisionSeedEstimate::cameraNames).orElse(""));
  }

  private void updateSeedHistory(double nowSeconds) {
    acceptedMeasurements.stream()
        .filter(VisionMeasurement::multiTag)
        .filter(measurement -> measurement.tagCount() >= VisionConstants.MIN_SEED_TAGS)
        .forEach(seedHistory::add);
    seedHistory.removeIf(
        measurement -> {
          double ageSeconds = nowSeconds - measurement.timestampSeconds();
          return !Double.isFinite(ageSeconds)
              || ageSeconds < -0.05
              || ageSeconds > VisionConstants.SEED_HISTORY_SECONDS;
        });
  }

  static Optional<VisionSeedEstimate> calculateStableSeedEstimate(
      List<VisionMeasurement> measurements, double nowSeconds) {
    List<VisionMeasurement> candidates =
        measurements.stream()
            .filter(VisionMeasurement::multiTag)
            .filter(measurement -> measurement.tagCount() >= VisionConstants.MIN_SEED_TAGS)
            .filter(
                measurement -> {
                  double ageSeconds = nowSeconds - measurement.timestampSeconds();
                  return ageSeconds >= -0.05
                      && ageSeconds <= VisionConstants.SEED_HISTORY_SECONDS;
                })
            .toList();
    if (candidates.size() < VisionConstants.MIN_SEED_SAMPLES) {
      return Optional.empty();
    }

    double totalWeight = 0.0;
    double weightedX = 0.0;
    double weightedY = 0.0;
    double weightedSin = 0.0;
    double weightedCos = 0.0;
    for (VisionMeasurement measurement : candidates) {
      double noise = Math.max(1e-6, measurementNoiseScore(measurement));
      double weight = 1.0 / (noise * noise);
      totalWeight += weight;
      weightedX += measurement.pose().getX() * weight;
      weightedY += measurement.pose().getY() * weight;
      weightedSin += Math.sin(measurement.pose().getRotation().getRadians()) * weight;
      weightedCos += Math.cos(measurement.pose().getRotation().getRadians()) * weight;
    }

    Pose2d consensusPose =
        new Pose2d(
            weightedX / totalWeight,
            weightedY / totalWeight,
            new Rotation2d(weightedCos / totalWeight, weightedSin / totalWeight));
    double maxTranslationSpread =
        candidates.stream()
            .mapToDouble(
                measurement ->
                    measurement
                        .pose()
                        .getTranslation()
                        .getDistance(consensusPose.getTranslation()))
            .max()
            .orElse(Double.POSITIVE_INFINITY);
    double maxHeadingSpreadDegrees =
        candidates.stream()
            .mapToDouble(
                measurement ->
                    Math.abs(
                        measurement
                            .pose()
                            .getRotation()
                            .minus(consensusPose.getRotation())
                            .getDegrees()))
            .max()
            .orElse(Double.POSITIVE_INFINITY);
    if (maxTranslationSpread > VisionConstants.MAX_SEED_TRANSLATION_SPREAD_METERS
        || maxHeadingSpreadDegrees > VisionConstants.MAX_SEED_HEADING_SPREAD_DEGREES) {
      return Optional.empty();
    }

    double latestTimestamp =
        candidates.stream()
            .mapToDouble(VisionMeasurement::timestampSeconds)
            .max()
            .orElse(Double.NaN);
    int minimumTagCount =
        candidates.stream().mapToInt(VisionMeasurement::tagCount).min().orElse(0);
    String cameraNames =
        candidates.stream()
            .map(VisionMeasurement::cameraName)
            .distinct()
            .sorted()
            .collect(Collectors.joining(", "));
    return Optional.of(
        new VisionSeedEstimate(
            consensusPose,
            latestTimestamp,
            candidates.size(),
            minimumTagCount,
            maxTranslationSpread,
            maxHeadingSpreadDegrees,
            cameraNames));
  }

  private static void publishCameraTelemetry(
      CameraConfig config, VisionCameraTelemetry telemetry) {
    String prefix = "Vision/" + telemetry.name();
    Pose3d candidatePose = telemetry.candidatePose();
    boolean hasPose = telemetry.hasPose();

    SmartDashboard.putString(prefix + "/Role", telemetry.role().name());
    SmartDashboard.putBoolean(prefix + "/Enabled", telemetry.enabled());
    SmartDashboard.putBoolean(prefix + "/Connected", telemetry.connected());
    SmartDashboard.putBoolean(prefix + "/FusionEnabled", telemetry.fusionEnabled());
    SmartDashboard.putBoolean(prefix + "/ShouldFuse", config.shouldFuse());
    SmartDashboard.putString(prefix + "/DriverStreamUrl", config.driverStreamUrl());
    SmartDashboard.putBoolean(prefix + "/HasTargets", telemetry.hasTargets());
    SmartDashboard.putBoolean(prefix + "/HasPose", hasPose);
    SmartDashboard.putBoolean(prefix + "/LastEstimateAccepted", telemetry.lastEstimateAccepted());
    SmartDashboard.putString(prefix + "/PoseSource", telemetry.source());
    SmartDashboard.putNumber(prefix + "/TagCount", telemetry.tagCount());
    SmartDashboard.putNumber(prefix + "/AvgDistanceMeters", telemetry.avgDistanceMeters());
    SmartDashboard.putNumber(prefix + "/Ambiguity", telemetry.ambiguity());
    SmartDashboard.putNumber(prefix + "/LatencyMs", telemetry.latencyMillis());
    SmartDashboard.putNumber(prefix + "/FPS", telemetry.fps());
    SmartDashboard.putNumber(prefix + "/SequenceId", telemetry.sequenceId());
    SmartDashboard.putNumber(prefix + "/TimestampSeconds", telemetry.timestampSeconds());
    SmartDashboard.putNumber(prefix + "/AcceptedCount", telemetry.acceptedCount());
    SmartDashboard.putNumber(prefix + "/RejectedCount", telemetry.rejectedCount());
    SmartDashboard.putNumber(prefix + "/CandidatePose/XMeters", hasPose ? candidatePose.getX() : Double.NaN);
    SmartDashboard.putNumber(prefix + "/CandidatePose/YMeters", hasPose ? candidatePose.getY() : Double.NaN);
    SmartDashboard.putNumber(prefix + "/CandidatePose/ZMeters", hasPose ? candidatePose.getZ() : Double.NaN);
    SmartDashboard.putNumber(
        prefix + "/CandidatePose/YawDeg",
        hasPose ? candidatePose.toPose2d().getRotation().getDegrees() : Double.NaN);
  }

  private static double measurementNoiseScore(VisionMeasurement measurement) {
    return measurement.stdDevs().get(0, 0)
        + measurement.stdDevs().get(1, 0)
        + measurement.stdDevs().get(2, 0);
  }
}
