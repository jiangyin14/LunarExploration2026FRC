package frc.robot.subsystems.fuel;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.FuelMechanismConstants;
import java.util.function.BooleanSupplier;

/** Maintains the driver's latched intake request. */
public class FuelIntakeSubsystem extends SubsystemBase {
  public enum Mode {
    STOPPED,
    INTAKING,
    EJECTING
  }

  private final IntakeIO io;
  private final BooleanSupplier globalEnableHeld;
  private boolean intakeLatched;
  private Mode mode = Mode.STOPPED;

  public FuelIntakeSubsystem(IntakeIO io) {
    this(io, () -> true);
  }

  public FuelIntakeSubsystem(IntakeIO io, BooleanSupplier globalEnableHeld) {
    this.io = io;
    this.globalEnableHeld = globalEnableHeld;
    applyMode();
  }

  /** Toggle the persistent intake request. */
  public void toggleIntake() {
    intakeLatched = !intakeLatched;
    updateMode();
  }

  /** Run the intake outward while the driver's eject command is held. */
  public void beginEjecting() {
    intakeLatched = false;
    setMode(Mode.EJECTING);
  }

  public void endEjecting() {
    if (mode == Mode.EJECTING) {
      setMode(Mode.STOPPED);
    }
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

  public boolean isEjectingFuel() {
    return mode == Mode.EJECTING;
  }

  @Override
  public void periodic() {
    boolean outputEnabled = DriverStation.isTeleopEnabled() && globalEnableHeld.getAsBoolean();
    if (!outputEnabled && mode != Mode.STOPPED) {
      stopAndReset();
    }

    io.updateOutputs();

    SmartDashboard.putString("Fuel/Intake/Mode", mode.name());
    SmartDashboard.putBoolean("Fuel/Intake/Latched", intakeLatched);
    SmartDashboard.putBoolean("Fuel/Intake/Ejecting", isEjectingFuel());
    SmartDashboard.putBoolean("Fuel/Intake/SafetyTriggerHeld", outputEnabled);
    SmartDashboard.putBoolean("Fuel/Intake/GlobalEnable", outputEnabled);
    SmartDashboard.putBoolean("Fuel/Intake/HardwareBound", io.isHardwareBound());
    SmartDashboard.putBoolean("Fuel/Intake/CANOnline", io.isConnected());
    SmartDashboard.putString("Fuel/Intake/HardwareStatus", io.getHardwareStatus());
    SmartDashboard.putString("Fuel/Intake/MotorModel", io.getMotorModel());
    SmartDashboard.putNumber("Fuel/Intake/TargetDutyCycle", io.getTargetDutyCycle());
    SmartDashboard.putNumber("Fuel/Intake/AppliedDutyCycle", io.getAppliedDutyCycle());
    SmartDashboard.putBoolean("Fuel/Intake/FOCRequested", io.isFocRequested());
    SmartDashboard.putNumber("Fuel/Intake/ProDeviceCount", io.getProDeviceCount());
    SmartDashboard.putNumber(
        "Fuel/Intake/ProLicensedDeviceCount", io.getProLicensedDeviceCount());
    SmartDashboard.putBoolean(
        "Fuel/Intake/UnlicensedFeatureFault", io.hasUnlicensedFeatureFault());
    SmartDashboard.putNumber(
        "Fuel/Intake/RampTimeSeconds", FuelMechanismConstants.INTAKE_RAMP_TIME_SECONDS);
  }

  private void updateMode() {
    setMode(intakeLatched ? Mode.INTAKING : Mode.STOPPED);
  }

  private void setMode(Mode newMode) {
    mode = newMode;
    applyMode();
  }

  private void applyMode() {
    switch (mode) {
      case INTAKING -> io.runForward();
      case EJECTING -> io.runReverse();
      case STOPPED -> io.stop();
    }
  }
}
