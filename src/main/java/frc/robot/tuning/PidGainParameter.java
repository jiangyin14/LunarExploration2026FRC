package frc.robot.tuning;

enum PidGainParameter {
  P("kP", 250.0, 0.01, 3),
  I("kI", 5.0, 0.0001, 5),
  D("kD", 50.0, 0.001, 4),
  S("kS", 5.0, 0.001, 4),
  V("kV", 20.0, 0.001, 4),
  A("kA", 10.0, 0.001, 4);

  private final String jsonKey;
  private final double max;
  private final double sliderStep;
  private final int displayDigits;

  PidGainParameter(String jsonKey, double max, double sliderStep, int displayDigits) {
    this.jsonKey = jsonKey;
    this.max = max;
    this.sliderStep = sliderStep;
    this.displayDigits = displayDigits;
  }

  String jsonKey() {
    return jsonKey;
  }

  double max() {
    return max;
  }

  double sliderStep() {
    return sliderStep;
  }

  int displayDigits() {
    return displayDigits;
  }
}
