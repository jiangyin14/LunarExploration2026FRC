package frc.robot.subsystems.vision;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import java.util.Comparator;

public record VisionMeasurement(
    String cameraName,
    Pose2d pose,
    double timestampSeconds,
    Matrix<N3, N1> stdDevs,
    int tagCount,
    double avgDistanceMeters,
    double ambiguity,
    boolean multiTag,
    boolean fusionEnabled) {
  public static final Comparator<VisionMeasurement> TIMESTAMP_SORTER =
      Comparator.comparingDouble(VisionMeasurement::timestampSeconds)
          .thenComparingDouble(
              measurement ->
                  measurement.stdDevs().get(0, 0)
                      + measurement.stdDevs().get(1, 0)
                      + measurement.stdDevs().get(2, 0));
}
