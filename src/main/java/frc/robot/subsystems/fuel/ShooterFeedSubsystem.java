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
    HORIZONTAL_JAM_CLEARING,
    VERTICAL_FEED_PULSE,
    MANUAL_FEEDING,
    SPINNING_UP,
    SHOOTING
  }

  private final ShooterIO shooterIO;
  private final FeedIO feedIO;
  private final BooleanSupplier safetyTriggerHeld;
  private final DoubleSupplier clockSeconds;
  private Mode mode = Mode.STOPPED;
  private double shootingStartTimeSeconds = Double.NaN;
  private double horizontalJamClearStartTimeSeconds = Double.NaN;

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

  public void beginShooting() {
    resetHorizontalJamClearTimer();
    shootingStartTimeSeconds = clockSeconds.getAsDouble();
    setMode(Mode.SPINNING_UP);
  }

  public void endShooting() {
    if (mode == Mode.SPINNING_UP || mode == Mode.SHOOTING) {
      resetShootingTimer();
      setMode(Mode.STOPPED);
    }
  }

  public void beginManualFeed() {
    resetShootingTimer();
    resetHorizontalJamClearTimer();
    setMode(Mode.MANUAL_FEEDING);
  }

  public void endManualFeed() {
    if (mode == Mode.MANUAL_FEEDING) {
      setMode(Mode.STOPPED);
    }
  }

  public void beginHorizontalJamClear() {
    resetShootingTimer();
    horizontalJamClearStartTimeSeconds = clockSeconds.getAsDouble();
    setMode(Mode.HORIZONTAL_JAM_CLEARING);
  }

  public void endHorizontalJamClear() {
    if (mode == Mode.HORIZONTAL_JAM_CLEARING) {
      resetHorizontalJamClearTimer();
      setMode(Mode.STOPPED);
    }
  }

  public void beginVerticalFeedPulse() {
    resetShootingTimer();
    resetHorizontalJamClearTimer();
    setMode(Mode.VERTICAL_FEED_PULSE);
  }

  public void endVerticalFeedPulse() {
    if (mode == Mode.VERTICAL_FEED_PULSE) {
      setMode(Mode.STOPPED);
    }
  }

  public void stopAndReset() {
    resetShootingTimer();
    resetHorizontalJamClearTimer();
    setMode(Mode.STOPPED);
  }

  /** Immediately clears all requested and ramped output when the safety trigger is released. */
  public void emergencyStop() {
    stopAndReset();
  }

  public Mode getMode() {
    return mode;
  }

  public double getShootingSpinUpElapsedSeconds() {
    if (Double.isNaN(shootingStartTimeSeconds)) {
      return 0.0;
    }
    return Math.max(0.0, clockSeconds.getAsDouble() - shootingStartTimeSeconds);
  }

  public double getHorizontalJamClearElapsedSeconds() {
    if (Double.isNaN(horizontalJamClearStartTimeSeconds)) {
      return 0.0;
    }
    return Math.max(0.0, clockSeconds.getAsDouble() - horizontalJamClearStartTimeSeconds);
  }

  @Override
  public void periodic() {
    boolean teleopEnabled = DriverStation.isTeleopEnabled();
    boolean rightSafetyRequired = mode != Mode.HORIZONTAL_JAM_CLEARING;
    boolean outputEnabled =
        teleopEnabled && (!rightSafetyRequired || safetyTriggerHeld.getAsBoolean());
    if (!teleopEnabled
        && (mode != Mode.STOPPED
            || shooterIO.getAppliedDutyCycle() != 0.0
            || feedIO.getHorizontalAppliedDutyCycle() != 0.0
            || feedIO.getVerticalAppliedDutyCycle() != 0.0)) {
      emergencyStop();
    } else if (!outputEnabled
        && (mode != Mode.STOPPED
            || shooterIO.getAppliedDutyCycle() != 0.0
            || feedIO.getVerticalAppliedDutyCycle() != 0.0)) {
      emergencyStop();
    }

    if (outputEnabled) {
      updateShootingSequence();
      updateHorizontalJamClear();
    }

    shooterIO.updateOutputs();

    SmartDashboard.putString("Fuel/ShooterFeed/Mode", mode.name());
    SmartDashboard.putBoolean("Fuel/ShooterFeed/SafetyTriggerHeld", outputEnabled);
    SmartDashboard.putNumber(
        "Fuel/ShooterFeed/FeedDelaySeconds",
        FuelMechanismConstants.SHOOTER_FEED_DELAY_SECONDS);
    SmartDashboard.putNumber(
        "Fuel/ShooterFeed/SpinUpElapsedSeconds", getShootingSpinUpElapsedSeconds());
    SmartDashboard.putBoolean("Fuel/ShooterFeed/FeedReady", mode == Mode.SHOOTING);
    SmartDashboard.putBoolean(
        "Fuel/Feed/HorizontalJamClearActive", mode == Mode.HORIZONTAL_JAM_CLEARING);
    SmartDashboard.putString(
        "Fuel/Feed/HorizontalJamClearPhase", horizontalJamClearPhase());
    SmartDashboard.putNumber(
        "Fuel/Feed/HorizontalJamClearElapsedSeconds", getHorizontalJamClearElapsedSeconds());
    SmartDashboard.putBoolean(
        "Fuel/Feed/VerticalPulseActive", mode == Mode.VERTICAL_FEED_PULSE);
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

  void updateHorizontalJamClear() {
    if (mode != Mode.HORIZONTAL_JAM_CLEARING) {
      return;
    }
    double periodSeconds = FuelMechanismConstants.FEEDER_H_JAM_CLEAR_PERIOD_SECONDS;
    double cyclePosition = getHorizontalJamClearElapsedSeconds() % periodSeconds;
    double direction = cyclePosition < periodSeconds / 2.0 ? 1.0 : -1.0;
    feedIO.runHorizontalOnly(
        direction * FuelMechanismConstants.FEEDER_H_JAM_CLEAR_DUTY_CYCLE);
  }

  private void resetShootingTimer() {
    shootingStartTimeSeconds = Double.NaN;
  }

  private void resetHorizontalJamClearTimer() {
    horizontalJamClearStartTimeSeconds = Double.NaN;
  }

  private String horizontalJamClearPhase() {
    if (mode != Mode.HORIZONTAL_JAM_CLEARING) {
      return "STOPPED";
    }
    double periodSeconds = FuelMechanismConstants.FEEDER_H_JAM_CLEAR_PERIOD_SECONDS;
    return getHorizontalJamClearElapsedSeconds() % periodSeconds < periodSeconds / 2.0
        ? "FORWARD"
        : "REVERSE";
  }

  private void applyMode() {
    switch (mode) {
      case HORIZONTAL_JAM_CLEARING -> {
        shooterIO.stop();
        feedIO.runHorizontalOnly(FuelMechanismConstants.FEEDER_H_JAM_CLEAR_DUTY_CYCLE);
      }
      case VERTICAL_FEED_PULSE -> {
        shooterIO.stop();
        feedIO.runVerticalOnly(FuelMechanismConstants.FEEDER_V_PULSE_DUTY_CYCLE);
      }
      case MANUAL_FEEDING -> {
        shooterIO.stop();
        feedIO.runForward();
      }
      case SPINNING_UP -> {
        shooterIO.runForward();
        feedIO.stop();
      }
      case SHOOTING -> {
        shooterIO.runForward();
        feedIO.runForward();
      }
      case STOPPED -> {
        shooterIO.stop();
        feedIO.stop();
      }
    }
  }
}
