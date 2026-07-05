package frc.robot.tuning;

import java.util.Locale;

public final class DriveFeedforwardCharacterization {
  private static final int MAX_SAMPLES = 600;
  private static final double MIN_SAMPLE_VOLTS = 0.05;
  private static final double MIN_SAMPLE_VELOCITY_RPS = 0.01;
  private static final double MIN_DENOMINATOR = 1.0e-9;

  private final double[] voltageSamples = new double[MAX_SAMPLES];
  private final double[] velocitySamples = new double[MAX_SAMPLES];
  private int sampleCount;

  public void clear() {
    sampleCount = 0;
  }

  public void addSample(double volts, double velocityRotationsPerSecond) {
    double sampleVolts = Math.abs(volts);
    double sampleVelocity = Math.abs(velocityRotationsPerSecond);
    if (sampleVolts < MIN_SAMPLE_VOLTS || sampleVelocity < MIN_SAMPLE_VELOCITY_RPS) {
      return;
    }

    if (sampleCount == MAX_SAMPLES) {
      System.arraycopy(voltageSamples, 1, voltageSamples, 0, MAX_SAMPLES - 1);
      System.arraycopy(velocitySamples, 1, velocitySamples, 0, MAX_SAMPLES - 1);
      sampleCount--;
    }

    voltageSamples[sampleCount] = sampleVolts;
    velocitySamples[sampleCount] = sampleVelocity;
    sampleCount++;
  }

  public Result calculate() {
    if (sampleCount < 8) {
      return Result.invalid(sampleCount, "Need at least 8 moving samples");
    }

    double sumX = 0.0;
    double sumY = 0.0;
    double sumX2 = 0.0;
    double sumXY = 0.0;
    for (int i = 0; i < sampleCount; i++) {
      double velocity = velocitySamples[i];
      double volts = voltageSamples[i];
      sumX += velocity;
      sumY += volts;
      sumX2 += velocity * velocity;
      sumXY += velocity * volts;
    }

    double denominator = sampleCount * sumX2 - sumX * sumX;
    if (Math.abs(denominator) < MIN_DENOMINATOR) {
      return Result.invalid(sampleCount, "Not enough velocity spread");
    }

    double kS = (sumY * sumX2 - sumX * sumXY) / denominator;
    double kV = (sampleCount * sumXY - sumX * sumY) / denominator;
    if (!Double.isFinite(kS) || !Double.isFinite(kV) || kS < 0.0 || kV <= 0.0) {
      return Result.invalid(sampleCount, "Regression produced unusable gains");
    }

    return new Result(sampleCount, true, kS, kV, "OK");
  }

  public record Result(int sampleCount, boolean valid, double kS, double kV, String message) {
    private static Result invalid(int sampleCount, String message) {
      return new Result(sampleCount, false, 0.0, 0.0, message);
    }

    String toJson() {
      return String.format(
          Locale.US,
          "{\"sampleCount\":%d,\"valid\":%s,\"kS\":%.9f,\"kV\":%.9f,\"message\":\"%s\"}",
          sampleCount,
          valid,
          kS,
          kV,
          escapeJson(message));
    }

    private static String escapeJson(String value) {
      return value.replace("\\", "\\\\").replace("\"", "\\\"");
    }
  }
}
