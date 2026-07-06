package frc.robot.tuning;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import java.util.Locale;

public record PidGains(double kP, double kI, double kD, double kS, double kV, double kA) {
  public static PidGains fromSlot0(Slot0Configs slot0) {
    return new PidGains(slot0.kP, slot0.kI, slot0.kD, slot0.kS, slot0.kV, slot0.kA);
  }

  public Slot0Configs toSlot0Configs(boolean useClosedLoopStaticSign) {
    Slot0Configs configs =
        new Slot0Configs()
            .withKP(kP)
            .withKI(kI)
            .withKD(kD)
            .withKS(kS)
            .withKV(kV)
            .withKA(kA);
    if (useClosedLoopStaticSign) {
      configs.withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
    }
    return configs;
  }

  double get(PidGainParameter parameter) {
    return switch (parameter) {
      case P -> kP;
      case I -> kI;
      case D -> kD;
      case S -> kS;
      case V -> kV;
      case A -> kA;
    };
  }

  PidGains with(PidGainParameter parameter, double value) {
    double clamped = clamp(parameter, value);
    return switch (parameter) {
      case P -> new PidGains(clamped, kI, kD, kS, kV, kA);
      case I -> new PidGains(kP, clamped, kD, kS, kV, kA);
      case D -> new PidGains(kP, kI, clamped, kS, kV, kA);
      case S -> new PidGains(kP, kI, kD, clamped, kV, kA);
      case V -> new PidGains(kP, kI, kD, kS, clamped, kA);
      case A -> new PidGains(kP, kI, kD, kS, kV, clamped);
    };
  }

  PidGains clampedToLimits() {
    return new PidGains(
        clamp(PidGainParameter.P, kP),
        clamp(PidGainParameter.I, kI),
        clamp(PidGainParameter.D, kD),
        clamp(PidGainParameter.S, kS),
        clamp(PidGainParameter.V, kV),
        clamp(PidGainParameter.A, kA));
  }

  private static double clamp(PidGainParameter parameter, double value) {
    return Math.min(parameter.max(), Math.max(0.0, value));
  }

  public String toJson() {
    return String.format(
        Locale.US,
        "{\"kP\":%.9f,\"kI\":%.9f,\"kD\":%.9f,\"kS\":%.9f,\"kV\":%.9f,\"kA\":%.9f}",
        kP,
        kI,
        kD,
        kS,
        kV,
        kA);
  }

  public String toJavaArgs() {
    return String.format(Locale.US, "%.6f, %.6f, %.6f, %.6f, %.6f, %.6f", kP, kI, kD, kS, kV, kA);
  }
}
