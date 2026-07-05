package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Transform3d;

public record CameraConfig(
    String name,
    VisionCameraRole role,
    Transform3d robotToCamera,
    String driverStreamUrl,
    boolean enabled,
    boolean fusionEnabled,
    double stdDevScale) {
  public boolean shouldFuse() {
    return enabled && fusionEnabled;
  }
}
