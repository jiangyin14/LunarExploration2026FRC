package frc.robot.tuning;

enum PidGainParameter {
  P("kP"),
  I("kI"),
  D("kD"),
  S("kS"),
  V("kV"),
  A("kA");

  private final String jsonKey;

  PidGainParameter(String jsonKey) {
    this.jsonKey = jsonKey;
  }

  String jsonKey() {
    return jsonKey;
  }
}
