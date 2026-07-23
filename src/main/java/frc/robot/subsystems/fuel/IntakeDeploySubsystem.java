package frc.robot.subsystems.fuel;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.BooleanSupplier;

/** Provides hold-to-run deployment control for the chain-driven Intake-F mechanism. */
public class IntakeDeploySubsystem extends SubsystemBase {
  public enum Motion {
    STOPPED,
    DEPLOYING,
    RETRACTING
  }

  private final IntakeDeployIO io;
  private final BooleanSupplier outputEnabledSupplier;
  private Motion motion = Motion.STOPPED;

  public IntakeDeploySubsystem(IntakeDeployIO io) {
    this(io, () -> true);
  }

  public IntakeDeploySubsystem(IntakeDeployIO io, BooleanSupplier outputEnabledSupplier) {
    this.io = io;
    this.outputEnabledSupplier = outputEnabledSupplier;
    applyMotion();
  }

  public void beginDeploying() {
    setMotion(Motion.DEPLOYING);
  }

  public void beginRetracting() {
    setMotion(Motion.RETRACTING);
  }

  public void stop() {
    setMotion(Motion.STOPPED);
  }

  public Motion getMotion() {
    return motion;
  }

  @Override
  public void periodic() {
    boolean outputEnabled =
        DriverStation.isTeleopEnabled() && outputEnabledSupplier.getAsBoolean();
    if (!outputEnabled && motion != Motion.STOPPED) {
      stop();
    }

    SmartDashboard.putString("Fuel/IntakeF/Motion", motion.name());
    SmartDashboard.putBoolean("Fuel/IntakeF/GlobalEnable", outputEnabled);
    SmartDashboard.putBoolean("Fuel/IntakeF/HardwareBound", io.isHardwareBound());
    SmartDashboard.putString("Fuel/IntakeF/MotorModel", io.getMotorModel());
    SmartDashboard.putNumber("Fuel/IntakeF/AppliedDutyCycle", io.getAppliedDutyCycle());
    SmartDashboard.putBoolean("Fuel/IntakeF/FOCRequested", io.isFocRequested());
    SmartDashboard.putNumber("Fuel/IntakeF/ProDeviceCount", io.getProDeviceCount());
    SmartDashboard.putNumber(
        "Fuel/IntakeF/ProLicensedDeviceCount", io.getProLicensedDeviceCount());
    SmartDashboard.putBoolean(
        "Fuel/IntakeF/UnlicensedFeatureFault", io.hasUnlicensedFeatureFault());
  }

  private void setMotion(Motion newMotion) {
    motion = newMotion;
    applyMotion();
  }

  private void applyMotion() {
    switch (motion) {
      case DEPLOYING -> io.deploy();
      case RETRACTING -> io.retract();
      case STOPPED -> io.stop();
    }
  }
}
