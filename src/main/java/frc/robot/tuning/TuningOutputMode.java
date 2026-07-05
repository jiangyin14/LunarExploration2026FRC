package frc.robot.tuning;

public enum TuningOutputMode {
  SINGLE_MOTOR("Selected motor only"),
  ALL_FB_VELOCITY("All FB velocity sweep"),
  FB_CHARACTERIZATION("All FB voltage characterization");

  private final String label;

  TuningOutputMode(String label) {
    this.label = label;
  }

  public String label() {
    return label;
  }

  public boolean usesAllDriveMotors() {
    return this == ALL_FB_VELOCITY || this == FB_CHARACTERIZATION;
  }

  public boolean isDriveCharacterization() {
    return this == FB_CHARACTERIZATION;
  }
}
