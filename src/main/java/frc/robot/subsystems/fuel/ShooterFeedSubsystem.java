package frc.robot.subsystems.fuel;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.FuelMechanismConstants;

/** Coordinates the shooter and lower feed motor so their direction always agrees. */
public class ShooterFeedSubsystem extends SubsystemBase {
  public enum Mode {
    STOPPED,
    SHOOTING,
    REVERSING
  }

  private final ShooterIO shooterIO;
  private final FeedIO feedIO;
  private Mode mode = Mode.STOPPED;
  private boolean shootingRequiresRearm;

  public ShooterFeedSubsystem(ShooterIO shooterIO, FeedIO feedIO) {
    this.shooterIO = shooterIO;
    this.feedIO = feedIO;
    applyMode();
  }

  /** Starts shooting unless a previous reverse operation still requires Y to be released. */
  public void beginShooting() {
    if (shootingRequiresRearm) {
      return;
    }
    setMode(Mode.SHOOTING);
  }

  public void endShooting() {
    if (mode == Mode.SHOOTING) {
      setMode(Mode.STOPPED);
    }
  }

  /**
   * Starts reverse. If Y is physically held, releasing A must not restart shooting until Y is
   * released and pressed again.
   */
  public void beginReverse(boolean shootingButtonHeld) {
    shootingRequiresRearm |= shootingButtonHeld;
    setMode(Mode.REVERSING);
  }

  /** Keeps A authoritative and notices if Y is pressed after reverse has already started. */
  public void maintainReverse(boolean shootingButtonHeld) {
    shootingRequiresRearm |= shootingButtonHeld;
    if (mode != Mode.REVERSING) {
      setMode(Mode.REVERSING);
    }
  }

  public void endReverse() {
    if (mode == Mode.REVERSING) {
      setMode(Mode.STOPPED);
    }
  }

  /** Called on the falling edge of Y so the next press can start a fresh shooting cycle. */
  public void rearmShooting() {
    shootingRequiresRearm = false;
  }

  public void stopAndReset() {
    shootingRequiresRearm = false;
    setMode(Mode.STOPPED);
  }

  public Mode getMode() {
    return mode;
  }

  public boolean isShootingRearmRequired() {
    return shootingRequiresRearm;
  }

  @Override
  public void periodic() {
    if (!DriverStation.isTeleopEnabled() && mode != Mode.STOPPED) {
      stopAndReset();
    }

    shooterIO.updateOutputs();

    SmartDashboard.putString("Fuel/ShooterFeed/Mode", mode.name());
    SmartDashboard.putBoolean("Fuel/ShooterFeed/YRearmRequired", shootingRequiresRearm);
    SmartDashboard.putBoolean("Fuel/Shooter/HardwareBound", shooterIO.isHardwareBound());
    SmartDashboard.putNumber("Fuel/Shooter/TargetDutyCycle", shooterIO.getTargetDutyCycle());
    SmartDashboard.putNumber("Fuel/Shooter/AppliedDutyCycle", shooterIO.getAppliedDutyCycle());
    SmartDashboard.putNumber(
        "Fuel/Shooter/RampTimeSeconds", FuelMechanismConstants.SHOOTER_RAMP_TIME_SECONDS);
    SmartDashboard.putBoolean("Fuel/Feed/HardwareBound", feedIO.isHardwareBound());
  }

  private void setMode(Mode newMode) {
    mode = newMode;
    applyMode();
  }

  private void applyMode() {
    switch (mode) {
      case SHOOTING -> {
        shooterIO.runForward();
        feedIO.runForward();
      }
      case REVERSING -> {
        shooterIO.runReverse();
        feedIO.runReverse();
      }
      case STOPPED -> {
        shooterIO.stop();
        feedIO.stop();
      }
    }
  }
}
