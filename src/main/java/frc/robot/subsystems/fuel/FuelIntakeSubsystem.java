package frc.robot.subsystems.fuel;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** Maintains the driver's latched intake request with a temporary reverse override. */
public class FuelIntakeSubsystem extends SubsystemBase {
  public enum Mode {
    STOPPED,
    INTAKING,
    REVERSING
  }

  private final IntakeIO io;
  private boolean intakeLatched;
  private boolean reversing;
  private Mode mode = Mode.STOPPED;

  public FuelIntakeSubsystem(IntakeIO io) {
    this.io = io;
    applyMode();
  }

  /** Toggle the persistent intake request. Toggles are ignored during a reverse override. */
  public void toggleIntake() {
    if (reversing) {
      return;
    }
    intakeLatched = !intakeLatched;
    updateMode();
  }

  public void beginReverse() {
    reversing = true;
    updateMode();
  }

  public void endReverse() {
    reversing = false;
    updateMode();
  }

  public void stopAndReset() {
    intakeLatched = false;
    reversing = false;
    updateMode();
  }

  public Mode getMode() {
    return mode;
  }

  public boolean isIntakeLatched() {
    return intakeLatched;
  }

  @Override
  public void periodic() {
    if (!DriverStation.isTeleopEnabled() && mode != Mode.STOPPED) {
      stopAndReset();
    }

    SmartDashboard.putString("Fuel/Intake/Mode", mode.name());
    SmartDashboard.putBoolean("Fuel/Intake/Latched", intakeLatched);
    SmartDashboard.putBoolean("Fuel/Intake/ReverseOverride", reversing);
    SmartDashboard.putBoolean("Fuel/Intake/HardwareBound", io.isHardwareBound());
    SmartDashboard.putString("Fuel/Intake/MotorModel", io.getMotorModel());
    SmartDashboard.putNumber("Fuel/Intake/AppliedDutyCycle", io.getAppliedDutyCycle());
  }

  private void updateMode() {
    mode = reversing ? Mode.REVERSING : intakeLatched ? Mode.INTAKING : Mode.STOPPED;
    applyMode();
  }

  private void applyMode() {
    switch (mode) {
      case INTAKING -> io.runForward();
      case REVERSING -> io.runReverse();
      case STOPPED -> io.stop();
    }
  }
}
