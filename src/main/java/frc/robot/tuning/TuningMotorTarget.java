package frc.robot.tuning;

public enum TuningMotorTarget {
  LF_TURN("LF-Turn", "LF_TURN_GAINS", 1, 0, false),
  LF_FB("LF-FB", "LF_FB_GAINS", 2, 0, true),
  RF_TURN("RF-Turn", "RF_TURN_GAINS", 3, 1, false),
  RF_FB("RF-FB", "RF_FB_GAINS", 4, 1, true),
  LB_TURN("LB-Turn", "LB_TURN_GAINS", 5, 2, false),
  LB_FB("LB-FB", "LB_FB_GAINS", 6, 2, true),
  RB_TURN("RB-Turn", "RB_TURN_GAINS", 7, 3, false),
  RB_FB("RB-FB", "RB_FB_GAINS", 8, 3, true);

  private final String name;
  private final String javaConstantName;
  private final int canId;
  private final int moduleIndex;
  private final boolean driveMotor;

  TuningMotorTarget(
      String name, String javaConstantName, int canId, int moduleIndex, boolean driveMotor) {
    this.name = name;
    this.javaConstantName = javaConstantName;
    this.canId = canId;
    this.moduleIndex = moduleIndex;
    this.driveMotor = driveMotor;
  }

  public String displayName() {
    return name;
  }

  public String javaConstantName() {
    return javaConstantName;
  }

  public int canId() {
    return canId;
  }

  public int moduleIndex() {
    return moduleIndex;
  }

  public boolean isDriveMotor() {
    return driveMotor;
  }

  public boolean isTurnMotor() {
    return !driveMotor;
  }

  public String label() {
    return name + " (ID " + canId + ")";
  }
}
