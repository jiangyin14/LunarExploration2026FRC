package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;

public record VisionCameraTelemetry(
    String name,
    VisionCameraRole role,
    boolean enabled,
    boolean fusionEnabled,
    boolean connected,
    boolean hasTargets,
    boolean hasPose,
    boolean lastEstimateAccepted,
    int tagCount,
    double avgDistanceMeters,
    double ambiguity,
    double timestampSeconds,
    double latencyMillis,
    double fps,
    long sequenceId,
    boolean multiTag,
    int acceptedCount,
    int rejectedCount,
    Pose3d candidatePose) {
  public static VisionCameraTelemetry empty(CameraConfig config) {
    return new VisionCameraTelemetry(
        config.name(),
        config.role(),
        config.enabled(),
        config.fusionEnabled(),
        false,
        false,
        false,
        false,
        0,
        Double.NaN,
        Double.NaN,
        -1.0,
        Double.NaN,
        Double.NaN,
        -1,
        false,
        0,
        0,
        Pose3d.kZero);
  }

  public VisionCameraTelemetry withConnection(boolean connected) {
    return new VisionCameraTelemetry(
        name,
        role,
        enabled,
        fusionEnabled,
        connected,
        hasTargets,
        hasPose,
        lastEstimateAccepted,
        tagCount,
        avgDistanceMeters,
        ambiguity,
        timestampSeconds,
        latencyMillis,
        fps,
        sequenceId,
        multiTag,
        acceptedCount,
        rejectedCount,
        candidatePose);
  }

  public VisionCameraTelemetry withCounts(int acceptedCount, int rejectedCount) {
    return new VisionCameraTelemetry(
        name,
        role,
        enabled,
        fusionEnabled,
        connected,
        hasTargets,
        hasPose,
        lastEstimateAccepted,
        tagCount,
        avgDistanceMeters,
        ambiguity,
        timestampSeconds,
        latencyMillis,
        fps,
        sequenceId,
        multiTag,
        acceptedCount,
        rejectedCount,
        candidatePose);
  }

  public String source() {
    if (!hasPose) {
      return "None";
    }
    return multiTag ? "MultiTag" : "SingleTag";
  }
}
