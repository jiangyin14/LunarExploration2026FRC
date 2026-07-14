package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;

final class StartupFieldControlState {
  private final double signalTimeoutSeconds;

  private boolean startupForwardCaptured;
  private Rotation2d startupForward = Rotation2d.kZero;
  private double lastHealthySampleSeconds = Double.NaN;
  private boolean pigeonHealthy;
  private boolean gyroFaultLatched;

  StartupFieldControlState(double signalTimeoutSeconds) {
    if (!Double.isFinite(signalTimeoutSeconds) || signalTimeoutSeconds <= 0.0) {
      throw new IllegalArgumentException("signalTimeoutSeconds must be positive and finite");
    }
    this.signalTimeoutSeconds = signalTimeoutSeconds;
  }

  boolean updateGyroSample(
      double nowSeconds, boolean sampleHealthy, Rotation2d currentPoseHeading) {
    boolean capturedThisUpdate = false;
    if (sampleHealthy) {
      lastHealthySampleSeconds = nowSeconds;
      if (!startupForwardCaptured) {
        startupForward = currentPoseHeading;
        startupForwardCaptured = true;
        capturedThisUpdate = true;
      }
    }

    pigeonHealthy =
        Double.isFinite(lastHealthySampleSeconds)
            && nowSeconds - lastHealthySampleSeconds <= signalTimeoutSeconds;
    if (startupForwardCaptured && !pigeonHealthy) {
      gyroFaultLatched = true;
    }
    return capturedThisUpdate;
  }

  boolean allowDrive(boolean safetyTriggerHeld) {
    if (gyroFaultLatched) {
      if (pigeonHealthy && !safetyTriggerHeld) {
        gyroFaultLatched = false;
      }
      return false;
    }
    return safetyTriggerHeld && startupForwardCaptured && pigeonHealthy;
  }

  boolean isStartupForwardCaptured() {
    return startupForwardCaptured;
  }

  Rotation2d getStartupForward() {
    return startupForward;
  }

  Rotation2d getStartupRelativeHeading(Rotation2d currentPoseHeading) {
    return currentPoseHeading.minus(startupForward);
  }

  boolean isPigeonHealthy() {
    return pigeonHealthy;
  }

  boolean isGyroFaultLatched() {
    return gyroFaultLatched;
  }
}
