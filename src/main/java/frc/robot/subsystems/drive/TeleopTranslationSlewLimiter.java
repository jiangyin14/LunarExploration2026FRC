package frc.robot.subsystems.drive;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

final class TeleopTranslationSlewLimiter {
  private final double maxDirectionRateRadiansPerSecond;
  private final double minTranslationSpeedMetersPerSecond;

  private boolean hasLimitedDirection;
  private double limitedDirectionRadians;
  private double lastTimestampSeconds;

  TeleopTranslationSlewLimiter(
      double maxDirectionRateRadiansPerSecond, double minTranslationSpeedMetersPerSecond) {
    this.maxDirectionRateRadiansPerSecond = maxDirectionRateRadiansPerSecond;
    this.minTranslationSpeedMetersPerSecond = minTranslationSpeedMetersPerSecond;
  }

  ChassisSpeeds calculate(
      ChassisSpeeds requestedSpeeds, double timestampSeconds, double seedDirectionRadians) {
    double translationMagnitude =
        Math.hypot(requestedSpeeds.vxMetersPerSecond, requestedSpeeds.vyMetersPerSecond);
    if (translationMagnitude < minTranslationSpeedMetersPerSecond) {
      reset();
      return new ChassisSpeeds(0.0, 0.0, requestedSpeeds.omegaRadiansPerSecond);
    }

    double requestedDirectionRadians =
        Math.atan2(requestedSpeeds.vyMetersPerSecond, requestedSpeeds.vxMetersPerSecond);
    if (!hasLimitedDirection) {
      limitedDirectionRadians = seedDirectionRadians;
      lastTimestampSeconds = timestampSeconds;
      hasLimitedDirection = true;
    } else {
      double elapsedSeconds = Math.max(0.0, timestampSeconds - lastTimestampSeconds);
      double maxDeltaRadians = maxDirectionRateRadiansPerSecond * elapsedSeconds;
      double directionErrorRadians =
          MathUtil.angleModulus(requestedDirectionRadians - limitedDirectionRadians);
      limitedDirectionRadians +=
          MathUtil.clamp(directionErrorRadians, -maxDeltaRadians, maxDeltaRadians);
      lastTimestampSeconds = timestampSeconds;
    }

    return new ChassisSpeeds(
        translationMagnitude * Math.cos(limitedDirectionRadians),
        translationMagnitude * Math.sin(limitedDirectionRadians),
        requestedSpeeds.omegaRadiansPerSecond);
  }

  void reset() {
    hasLimitedDirection = false;
    limitedDirectionRadians = 0.0;
    lastTimestampSeconds = 0.0;
  }
}
