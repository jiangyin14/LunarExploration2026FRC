package frc.robot.subsystems.fuel;

import edu.wpi.first.wpilibj.Servo;
import frc.robot.constants.FuelMechanismConstants;

/** Drives the paired Actuonix shooter-angle actuators as standard RC linear servos. */
public final class PwmShooterAngleIO implements ShooterAngleIO {
  private final Servo leftActuator =
      new Servo(FuelMechanismConstants.SHOOTER_ANGLE_LEFT_PWM_PORT);
  private final Servo rightActuator =
      new Servo(FuelMechanismConstants.SHOOTER_ANGLE_RIGHT_PWM_PORT);
  private double commandedPosition = Double.NaN;

  public PwmShooterAngleIO() {
    configureActuonixPulseRange(leftActuator);
    configureActuonixPulseRange(rightActuator);
    stop();
  }

  @Override
  public void updateInputs(Inputs inputs) {
    inputs.hardwareBound = true;
    inputs.fullyExtended = false;
    inputs.fullyRetracted = false;
    inputs.position = commandedPosition;
  }

  @Override
  public void extend() {
    commandPosition(FuelMechanismConstants.SHOOTER_ANGLE_FULLY_EXTENDED_POSITION);
  }

  @Override
  public void retract() {
    commandPosition(FuelMechanismConstants.SHOOTER_ANGLE_FULLY_RETRACTED_POSITION);
  }

  @Override
  public void stop() {
    leftActuator.setDisabled();
    rightActuator.setDisabled();
    commandedPosition = Double.NaN;
  }

  private void commandPosition(double position) {
    leftActuator.set(position);
    rightActuator.set(position);
    commandedPosition = position;
  }

  private static void configureActuonixPulseRange(Servo actuator) {
    actuator.setBoundsMicroseconds(
        FuelMechanismConstants.SHOOTER_ANGLE_MAX_PULSE_MICROSECONDS,
        0,
        0,
        0,
        FuelMechanismConstants.SHOOTER_ANGLE_MIN_PULSE_MICROSECONDS);
  }
}
