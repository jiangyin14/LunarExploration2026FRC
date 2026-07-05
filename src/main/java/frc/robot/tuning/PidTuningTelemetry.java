package frc.robot.tuning;

import java.util.Locale;

public record PidTuningTelemetry(
    TuningMotorTarget target,
    double positionRotations,
    double velocityRotationsPerSecond,
    double motorVoltage,
    double supplyCurrent,
    double statorCurrent,
    double closedLoopError,
    double closedLoopReference,
    double closedLoopOutput) {
  public static PidTuningTelemetry empty(TuningMotorTarget target) {
    return new PidTuningTelemetry(target, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  }

  String toJson() {
    return String.format(
        Locale.US,
        "{\"target\":\"%s\",\"positionRotations\":%.9f,\"velocityRotationsPerSecond\":%.9f,"
            + "\"motorVoltage\":%.9f,\"supplyCurrent\":%.9f,\"statorCurrent\":%.9f,"
            + "\"closedLoopError\":%.9f,\"closedLoopReference\":%.9f,\"closedLoopOutput\":%.9f}",
        target.name(),
        positionRotations,
        velocityRotationsPerSecond,
        motorVoltage,
        supplyCurrent,
        statorCurrent,
        closedLoopError,
        closedLoopReference,
        closedLoopOutput);
  }
}
