package frc.robot.subsystems.fuel;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.constants.CanIdConstants;
import frc.robot.constants.FuelMechanismConstants;

/** Drives the paired Actuonix shooter-angle actuators as standard RC linear servos. */
public final class PwmShooterAngleIO implements ShooterAngleIO {
  private static final CANBus MECHANISM_CAN_BUS = new CANBus(CanIdConstants.MECHANISM_CAN_BUS);

  private final Servo leftActuator =
      new Servo(FuelMechanismConstants.SHOOTER_ANGLE_LEFT_PWM_PORT);
  private final Servo rightActuator =
      new Servo(FuelMechanismConstants.SHOOTER_ANGLE_RIGHT_PWM_PORT);
  private final CANcoder angleEncoder =
      new CANcoder(CanIdConstants.SHOOTER_ANGLE_ENCODER, MECHANISM_CAN_BUS);
  private final StatusSignal<Angle> absolutePosition = angleEncoder.getAbsolutePosition();
  private double commandedPosition;
  private double jogDirection;
  private double lastUpdateTimeSeconds;
  private boolean outputActivated;

  public PwmShooterAngleIO() {
    lastUpdateTimeSeconds = Timer.getFPGATimestamp();
    absolutePosition.setUpdateFrequency(50.0);
    Preferences.initDouble(
        FuelMechanismConstants.SHOOTER_ANGLE_POSITION_PREFERENCE_KEY,
        FuelMechanismConstants.SHOOTER_ANGLE_INITIAL_POSITION);
    commandedPosition =
        MathUtil.clamp(
            Preferences.getDouble(
                FuelMechanismConstants.SHOOTER_ANGLE_POSITION_PREFERENCE_KEY,
                FuelMechanismConstants.SHOOTER_ANGLE_INITIAL_POSITION),
            FuelMechanismConstants.SHOOTER_ANGLE_FULLY_RETRACTED_POSITION,
            FuelMechanismConstants.SHOOTER_ANGLE_FULLY_EXTENDED_POSITION);
    leftActuator.setDisabled();
    rightActuator.setDisabled();
  }

  @Override
  public void updateInputs(Inputs inputs) {
    double nowSeconds = Timer.getFPGATimestamp();
    double dtSeconds =
        MathUtil.clamp(
            nowSeconds - lastUpdateTimeSeconds,
            0.0,
            FuelMechanismConstants.SHOOTER_ANGLE_MAX_UPDATE_SECONDS);
    lastUpdateTimeSeconds = nowSeconds;

    BaseStatusSignal.refreshAll(absolutePosition);
    boolean encoderValid = absolutePosition.getStatus().isOK();
    double absoluteRotations = absolutePosition.getValueAsDouble();

    if (jogDirection != 0.0) {
      commandedPosition = calculateNextPosition(commandedPosition, jogDirection, dtSeconds);
      commandPosition(commandedPosition);
    }

    inputs.hardwareBound = encoderValid;
    inputs.absolutePositionRotations = encoderValid ? absoluteRotations : Double.NaN;
    inputs.position = commandedPosition;
    inputs.commandedPosition = commandedPosition;
    inputs.fullyExtended =
        commandedPosition
            >= FuelMechanismConstants.SHOOTER_ANGLE_FULLY_EXTENDED_POSITION
                - FuelMechanismConstants.SHOOTER_ANGLE_ENDPOINT_TOLERANCE;
    inputs.fullyRetracted =
        commandedPosition
            <= FuelMechanismConstants.SHOOTER_ANGLE_FULLY_RETRACTED_POSITION
                + FuelMechanismConstants.SHOOTER_ANGLE_ENDPOINT_TOLERANCE;
  }

  @Override
  public void extend() {
    outputActivated = true;
    jogDirection = 1.0;
    lastUpdateTimeSeconds = Timer.getFPGATimestamp();
  }

  @Override
  public void retract() {
    outputActivated = true;
    jogDirection = -1.0;
    lastUpdateTimeSeconds = Timer.getFPGATimestamp();
  }

  @Override
  public void stop() {
    jogDirection = 0.0;
    lastUpdateTimeSeconds = Timer.getFPGATimestamp();
    if (!outputActivated) {
      return;
    }
    commandPosition(commandedPosition);
    Preferences.setDouble(
        FuelMechanismConstants.SHOOTER_ANGLE_POSITION_PREFERENCE_KEY, commandedPosition);
  }

  private void commandPosition(double position) {
    commandedPosition =
        MathUtil.clamp(
            position,
            FuelMechanismConstants.SHOOTER_ANGLE_FULLY_RETRACTED_POSITION,
            FuelMechanismConstants.SHOOTER_ANGLE_FULLY_EXTENDED_POSITION);
    int pulseMicroseconds = pulseMicrosecondsForPosition(commandedPosition);
    leftActuator.setPulseTimeMicroseconds(pulseMicroseconds);
    rightActuator.setPulseTimeMicroseconds(pulseMicroseconds);
  }

  static int pulseMicrosecondsForPosition(double position) {
    double clamped = MathUtil.clamp(position, 0.0, 1.0);
    return (int)
        Math.round(
            FuelMechanismConstants.SHOOTER_ANGLE_MIN_PULSE_MICROSECONDS
                + clamped
                    * (FuelMechanismConstants.SHOOTER_ANGLE_MAX_PULSE_MICROSECONDS
                        - FuelMechanismConstants.SHOOTER_ANGLE_MIN_PULSE_MICROSECONDS));
  }

  static double calculateNextPosition(
      double currentPosition, double direction, double dtSeconds) {
    double nextPosition =
        currentPosition
            + Math.copySign(
                FuelMechanismConstants.SHOOTER_ANGLE_JOG_RATE_PER_SECOND * dtSeconds,
                direction);
    return MathUtil.clamp(
        nextPosition,
        FuelMechanismConstants.SHOOTER_ANGLE_FULLY_RETRACTED_POSITION,
        FuelMechanismConstants.SHOOTER_ANGLE_FULLY_EXTENDED_POSITION);
  }
}
