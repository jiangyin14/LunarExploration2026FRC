package frc.robot.tuning;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

class TuningStepPlanner {
  private static final double MIN_STEP_SCALE = 0.0001;

  private final TuningMotorTarget target;
  private final PidGainParameter[] order;
  private final List<String> history = new ArrayList<>();

  private PidGains best;
  private PidGains candidate;
  private int parameterIndex;
  private double direction = 1.0;
  private double step;
  private boolean mechanicalHold;
  private String recommendation = "Ready";

  TuningStepPlanner(TuningMotorTarget target, PidGains initialGains) {
    this.target = target;
    this.order =
        target.isTurnMotor()
            ? new PidGainParameter[] {
              PidGainParameter.P,
              PidGainParameter.D,
              PidGainParameter.S,
              PidGainParameter.V,
              PidGainParameter.A,
              PidGainParameter.I
            }
            : new PidGainParameter[] {
              PidGainParameter.S,
              PidGainParameter.V,
              PidGainParameter.P,
              PidGainParameter.D,
              PidGainParameter.A,
              PidGainParameter.I
            };
    reset(initialGains);
  }

  void reset(PidGains gains) {
    best = gains;
    candidate = gains;
    parameterIndex = 0;
    direction = 1.0;
    step = initialStep(currentParameter(), best);
    mechanicalHold = false;
    recommendation = "Start test to apply first candidate";
    history.clear();
  }

  PidGains beginCandidate() {
    mechanicalHold = false;
    candidate = nextCandidateFromBest();
    recommendation = describeCandidate("Testing");
    return candidate;
  }

  PidGains applyFeedback(TuningFeedback feedback) {
    if (feedback == TuningFeedback.MECHANICAL_GEARING) {
      mechanicalHold = true;
      candidate = best;
      recommendation = "Mechanical gearing suspected; PID search paused for " + target.label();
      history.add("MECHANICAL " + target.label() + " held at " + best.toJavaArgs());
      return candidate;
    }

    mechanicalHold = false;
    if (feedback == TuningFeedback.SMALLER) {
      best = candidate;
      history.add("SMALLER accepted " + currentParameter().jsonKey() + " -> " + best.toJavaArgs());
      candidate = nextCandidateFromBest();
      recommendation = describeCandidate("Accepted; next");
      return candidate;
    }

    direction *= -1.0;
    step *= 0.5;
    history.add("LARGER rejected " + currentParameter().jsonKey() + "; step now " + format(step));
    if (step < minimumStep(currentParameter())) {
      advanceParameter();
    }
    candidate = nextCandidateFromBest();
    recommendation = describeCandidate("Rejected; next");
    return candidate;
  }

  PidGains best() {
    return best;
  }

  PidGains candidate() {
    return candidate;
  }

  boolean hasMechanicalHold() {
    return mechanicalHold;
  }

  String recommendation() {
    return recommendation;
  }

  String historyJson() {
    StringBuilder builder = new StringBuilder("[");
    for (int i = 0; i < history.size(); i++) {
      if (i > 0) {
        builder.append(',');
      }
      builder.append('"').append(escape(history.get(i))).append('"');
    }
    return builder.append(']').toString();
  }

  String currentParameterName() {
    return currentParameter().jsonKey();
  }

  private PidGains nextCandidateFromBest() {
    PidGainParameter parameter = currentParameter();
    double nextValue = best.get(parameter) + direction * step;
    return best.with(parameter, clamp(parameter, nextValue));
  }

  private void advanceParameter() {
    parameterIndex = (parameterIndex + 1) % order.length;
    direction = 1.0;
    step = initialStep(currentParameter(), best);
  }

  private PidGainParameter currentParameter() {
    return order[parameterIndex];
  }

  private String describeCandidate(String prefix) {
    return prefix
        + " "
        + currentParameter().jsonKey()
        + " "
        + (direction > 0 ? "+" : "-")
        + format(step);
  }

  private static double initialStep(PidGainParameter parameter, PidGains gains) {
    return switch (parameter) {
      case P -> Math.max(0.05, Math.abs(gains.kP()) * 0.10);
      case I -> Math.max(0.0001, Math.abs(gains.kI()) * 0.25);
      case D -> Math.max(0.005, Math.abs(gains.kD()) * 0.20);
      case S -> Math.max(0.005, Math.abs(gains.kS()) * 0.20);
      case V -> Math.max(0.005, Math.abs(gains.kV()) * 0.10);
      case A -> Math.max(0.005, Math.abs(gains.kA()) * 0.25);
    };
  }

  private static double minimumStep(PidGainParameter parameter) {
    return initialStep(parameter, new PidGains(1.0, 1.0, 1.0, 1.0, 1.0, 1.0)) * MIN_STEP_SCALE;
  }

  private static double clamp(PidGainParameter parameter, double value) {
    double max =
        switch (parameter) {
          case P -> 250.0;
          case I -> 5.0;
          case D -> 50.0;
          case S -> 5.0;
          case V -> 20.0;
          case A -> 10.0;
        };
    return Math.min(max, Math.max(0.0, value));
  }

  private static String format(double value) {
    return String.format(Locale.US, "%.6f", value);
  }

  private static String escape(String value) {
    return value.replace("\\", "\\\\").replace("\"", "\\\"");
  }
}
