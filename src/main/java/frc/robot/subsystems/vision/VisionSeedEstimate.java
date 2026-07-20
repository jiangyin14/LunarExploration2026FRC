package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;

/** Stable multi-frame vision estimate that is safe to consider for initial pose seeding. */
public record VisionSeedEstimate(
    Pose2d pose,
    double latestTimestampSeconds,
    int sampleCount,
    int minimumTagCount,
    double maxTranslationSpreadMeters,
    double maxHeadingSpreadDegrees,
    String cameraNames) {}
