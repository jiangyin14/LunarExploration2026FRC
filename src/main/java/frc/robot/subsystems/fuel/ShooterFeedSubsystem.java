package frc.robot.subsystems.fuel;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.FuelMechanismConstants;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/** Coordinates the shooter and lower feed motor so their direction always agrees. */
public class ShooterFeedSubsystem extends SubsystemBase {
  public enum Mode {
    STOPPED,
    SPINNING_UP,
    SHOOTING,
    REVERSING
  }

  private final ShooterIO shooterIO;
  private final FeedIO feedIO;
  private final BooleanSupplier safetyTriggerHeld;
  private final DoubleSupplier clockSeconds;
  private Mode mode = Mode.STOPPED;
  private boolean shootingRequiresRearm;
  private double shootingStartTimeSeconds = Double.NaN;

  public ShooterFeedSubsystem(ShooterIO shooterIO, FeedIO feedIO) {
    this(shooterIO, feedIO, () -> true, Timer::getFPGATimestamp);
  }

  public ShooterFeedSubsystem(
      ShooterIO shooterIO, FeedIO feedIO, BooleanSupplier safetyTriggerHeld) {
    this(shooterIO, feedIO, safetyTriggerHeld, Timer::getFPGATimestamp);
  }

  ShooterFeedSubsystem(
      ShooterIO shooterIO,
      FeedIO feedIO,
      BooleanSupplier safetyTriggerHeld,
      DoubleSupplier clockSeconds) {
    this.shooterIO = shooterIO;
    this.feedIO = feedIO;
    this.safetyTriggerHeld = safetyTriggerHeld;
    this.clockSeconds = clockSeconds;
    applyMode();
  }

  /** Starts shooting unless a previous reverse operation still requires Y to be released. */
  public void beginShooting() {
    if (shootingRequiresRearm) {
      return;
    }
    shootingStartTimeSeconds = clockSeconds.getAsDouble();
    setMode(Mode.SPINNING_UP);
  }

  public void endShooting() {
    if (mode == Mode.SPINNING_UP || mode == Mode.SHOOTING) {
      resetShootingTimer();
      setMode(Mode.STOPPED);
    }
  }

  /**
   * Starts reverse. If Y is physically held, releasing A must not restart shooting until Y is
   * released and pressed again.
   */
  public void beginReverse(boolean shootingButtonHeld) {
    shootingRequiresRearm |= shootingButtonHeld;
    resetShootingTimer();
    setMode(Mode.REVERSING);
  }

  /** Keeps A authoritative and notices if Y is pressed after reverse has already started. */
  public void maintainReverse(boolean shootingButtonHeld) {
    shootingRequiresRearm |= shootingButtonHeld;
    if (mode != Mode.REVERSING) {
      resetShootingTimer();
      setMode(Mode.REVERSING);
    }
  }

  public void endReverse() {
    if (mode == Mode.REVERSING) {
      resetShootingTimer();
      setMode(Mode.STOPPED);
    }
  }

  /** Called on the falling edge of Y so the next press can start a fresh shooting cycle. */
  public void rearmShooting() {
    shootingRequiresRearm = false;
  }

  public void stopAndReset() {
    shootingRequiresRearm = false;
    resetShootingTimer();
    setMode(Mode.STOPPED);
  }

  /** Immediately clears all requested and ramped output when the safety trigger is released. */
  public void emergencyStop() {
    stopAndReset();
  }

  public Mode getMode() {
    return mode;
  }

  public boolean isShootingRearmRequired() {
    return shootingRequiresRearm;
  }

  public double getShootingSpinUpElapsedSeconds() {
    if (Double.isNaN(shootingStartTimeSeconds)) {
      return 0.0;
    }
    return Math.max(0.0, clockSeconds.getAsDouble() - shootingStartTimeSeconds);
  }

  @Override
  public void periodic() {
    boolean outputEnabled = DriverStation.isTeleopEnabled() && safetyTriggerHeld.getAsBoolean();
    if (!outputEnabled
        && (mode != Mode.STOPPED
            || shooterIO.getAppliedDutyCycle() != 0.0
            || feedIO.getHorizontalAppliedDutyCycle() != 0.0
            || feedIO.getVerticalAppliedDutyCycle() != 0.0)) {
      emergencyStop();
    }

    if (outputEnabled) {
      updateShootingSequence();
    }

    shooterIO.updateOutputs();

    SmartDashboard.putString("Fuel/ShooterFeed/Mode", mode.name());
    SmartDashboard.putBoolean("Fuel/ShooterFeed/SafetyTriggerHeld", outputEnabled);
    SmartDashboard.putBoolean("Fuel/ShooterFeed/YRearmRequired", shootingRequiresRearm);
    SmartDashboard.putNumber(
        "Fuel/ShooterFeed/FeedDelaySeconds",
        FuelMechanismConstants.SHOOTER_FEED_DELAY_SECONDS);
    SmartDashboard.putNumber(
        "Fuel/ShooterFeed/SpinUpElapsedSeconds", getShootingSpinUpElapsedSeconds());
    SmartDashboard.putBoolean("Fuel/ShooterFeed/FeedReady", mode == Mode.SHOOTING);
    SmartDashboard.putBoolean("Fuel/Shooter/HardwareBound", shooterIO.isHardwareBound());
    SmartDashboard.putString("Fuel/Shooter/MotorModel", shooterIO.getMotorModel());
    SmartDashboard.putNumber("Fuel/Shooter/TargetDutyCycle", shooterIO.getTargetDutyCycle());
    SmartDashboard.putNumber("Fuel/Shooter/AppliedDutyCycle", shooterIO.getAppliedDutyCycle());
    SmartDashboard.putNumber(
        "Fuel/Shooter/RampTimeSeconds", FuelMechanismConstants.SHOOTER_RAMP_TIME_SECONDS);
    SmartDashboard.putBoolean("Fuel/Feed/HardwareBound", feedIO.isHardwareBound());
    SmartDashboard.putString("Fuel/Feed/MotorModel", feedIO.getMotorModel());
    SmartDashboard.putNumber(
        "Fuel/Feed/HorizontalAppliedDutyCycle", feedIO.getHorizontalAppliedDutyCycle());
    SmartDashboard.putNumber(
        "Fuel/Feed/VerticalAppliedDutyCycle", feedIO.getVerticalAppliedDutyCycle());
  }

  private void setMode(Mode newMode) {
    mode = newMode;
    applyMode();
  }

  void updateShootingSequence() {
    if (mode == Mode.SPINNING_UP
        && getShootingSpinUpElapsedSeconds()
            >= FuelMechanismConstants.SHOOTER_FEED_DELAY_SECONDS) {
      setMode(Mode.SHOOTING);
    }
  }

  private void resetShootingTimer() {
    shootingStartTimeSeconds = Double.NaN;
  }

  private void applyMode() {
    switch (mode) {
      case SPINNING_UP -> {
        shooterIO.runForward();
        feedIO.stop();
      }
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
