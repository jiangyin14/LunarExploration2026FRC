package frc.robot.subsystems.fuel;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.BooleanSupplier;

/** Maintains the driver's latched intake request. */
public class FuelIntakeSubsystem extends SubsystemBase {
  public enum Mode {
    STOPPED,
    INTAKING
  }

  private final IntakeIO io;
  private final BooleanSupplier safetyTriggerHeld;
  private boolean intakeLatched;
  private Mode mode = Mode.STOPPED;

  public FuelIntakeSubsystem(IntakeIO io) {
    this(io, () -> true);
  }

  public FuelIntakeSubsystem(IntakeIO io, BooleanSupplier safetyTriggerHeld) {
    this.io = io;
    this.safetyTriggerHeld = safetyTriggerHeld;
    applyMode();
  }

  /** Toggle the persistent intake request. */
  public void toggleIntake() {
    intakeLatched = !intakeLatched;
    updateMode();
  }

  public void stopAndReset() {
    intakeLatched = false;
    updateMode();
  }

  public Mode getMode() {
    return mode;
  }

  public boolean isIntakeLatched() {
    return intakeLatched;
  }

  public boolean isCollectingFuel() {
    return mode == Mode.INTAKING;
  }

  @Override
  public void periodic() {
    boolean outputEnabled = DriverStation.isTeleopEnabled() && safetyTriggerHeld.getAsBoolean();
    if (!outputEnabled && mode != Mode.STOPPED) {
      stopAndReset();
    }

    SmartDashboard.putString("Fuel/Intake/Mode", mode.name());
    SmartDashboard.putBoolean("Fuel/Intake/Latched", intakeLatched);
    SmartDashboard.putBoolean("Fuel/Intake/SafetyTriggerHeld", outputEnabled);
    SmartDashboard.putBoolean("Fuel/Intake/HardwareBound", io.isHardwareBound());
    SmartDashboard.putString("Fuel/Intake/MotorModel", io.getMotorModel());
    SmartDashboard.putNumber("Fuel/Intake/AppliedDutyCycle", io.getAppliedDutyCycle());
  }

  private void updateMode() {
    mode = intakeLatched ? Mode.INTAKING : Mode.STOPPED;
    applyMode();
  }

  private void applyMode() {
    switch (mode) {
      case INTAKING -> io.runForward();
      case STOPPED -> io.stop();
    }
  }
}
