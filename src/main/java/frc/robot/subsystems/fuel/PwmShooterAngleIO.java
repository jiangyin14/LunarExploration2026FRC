package frc.robot.subsystems.fuel;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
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
  private double minimumAbsolutePositionRotations = Double.NaN;
  private double maximumAbsolutePositionRotations = Double.NaN;
  private boolean minimumCalibrated;
  private boolean maximumCalibrated;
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
    double storedMinimum =
        Preferences.getDouble(
            FuelMechanismConstants.SHOOTER_ANGLE_MINIMUM_ABSOLUTE_POSITION_PREFERENCE_KEY,
            Double.NaN);
    if (Double.isFinite(storedMinimum)) {
      minimumAbsolutePositionRotations = normalizeAbsoluteRotations(storedMinimum);
      minimumCalibrated = true;
    }
    double storedMaximum =
        Preferences.getDouble(
            FuelMechanismConstants.SHOOTER_ANGLE_MAXIMUM_ABSOLUTE_POSITION_PREFERENCE_KEY,
            Double.NaN);
    if (Double.isFinite(storedMaximum)) {
      maximumAbsolutePositionRotations = normalizeAbsoluteRotations(storedMaximum);
      maximumCalibrated = true;
    }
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

    StatusCode refreshStatus = BaseStatusSignal.refreshAll(absolutePosition);
    double absoluteRotations = absolutePosition.getValueAsDouble();
    boolean encoderValid =
        refreshStatus.isOK()
            && absolutePosition.getStatus().isOK()
            && Double.isFinite(absoluteRotations);
    double normalizedAbsoluteRotations =
        encoderValid ? normalizeAbsoluteRotations(absoluteRotations) : Double.NaN;

    if (jogDirection != 0.0) {
      commandedPosition = calculateNextPosition(commandedPosition, jogDirection, dtSeconds);
      commandPosition(commandedPosition);
    }

    inputs.hardwareBound = encoderValid;
    inputs.absolutePositionValid = encoderValid;
    inputs.absolutePositionRotations = encoderValid ? absoluteRotations : Double.NaN;
    inputs.normalizedAbsolutePositionRotations = normalizedAbsoluteRotations;
    inputs.minimumCalibrated = minimumCalibrated;
    inputs.maximumCalibrated = maximumCalibrated;
    inputs.minimumAbsolutePositionRotations = minimumAbsolutePositionRotations;
    inputs.maximumAbsolutePositionRotations = maximumAbsolutePositionRotations;
    inputs.calibrationSpanRotations =
        minimumCalibrated && maximumCalibrated
            ? calculateEncoderDeltaFromMinimumRotations(
                maximumAbsolutePositionRotations, minimumAbsolutePositionRotations)
            : Double.NaN;
    inputs.calibrationSpanDegrees = inputs.calibrationSpanRotations * 360.0;
    inputs.calibrationValid = isCalibrationSpanValid(inputs.calibrationSpanRotations);
    double unboundedMeasuredPosition =
        encoderValid && inputs.calibrationValid
            ? calculateUnboundedCalibratedPosition(
                normalizedAbsoluteRotations,
                minimumAbsolutePositionRotations,
                maximumAbsolutePositionRotations)
            : Double.NaN;
    inputs.measuredPositionValid = Double.isFinite(unboundedMeasuredPosition);
    inputs.positionInCalibratedRange =
        inputs.measuredPositionValid
            && unboundedMeasuredPosition
                >= -FuelMechanismConstants.SHOOTER_ANGLE_CALIBRATED_RANGE_TOLERANCE
            && unboundedMeasuredPosition
                <= 1.0 + FuelMechanismConstants.SHOOTER_ANGLE_CALIBRATED_RANGE_TOLERANCE;
    inputs.measuredPosition =
        inputs.measuredPositionValid
            ? scaleCalibratedFractionToPosition(
                clampAndSnapCalibratedPosition(unboundedMeasuredPosition))
            : Double.NaN;
    inputs.measuredPositionPercent = inputs.measuredPosition * 100.0;
    inputs.encoderDeltaFromMinimumRotations =
        encoderValid && minimumCalibrated
            ? calculateEncoderDeltaFromMinimumRotations(
                normalizedAbsoluteRotations, minimumAbsolutePositionRotations)
            : Double.NaN;
    inputs.encoderDeltaFromMinimumDegrees = inputs.encoderDeltaFromMinimumRotations * 360.0;
    inputs.position = inputs.measuredPositionValid ? inputs.measuredPosition : commandedPosition;
    inputs.commandedPosition = commandedPosition;
    inputs.fullyExtended =
        inputs.measuredPositionValid
            ? unboundedMeasuredPosition
                >= 1.0 - FuelMechanismConstants.SHOOTER_ANGLE_ENDPOINT_TOLERANCE
            : commandedPosition
                >= FuelMechanismConstants.SHOOTER_ANGLE_FULLY_EXTENDED_POSITION
                    - FuelMechanismConstants.SHOOTER_ANGLE_ENDPOINT_TOLERANCE;
    inputs.fullyRetracted =
        inputs.measuredPositionValid
            ? unboundedMeasuredPosition
                <= FuelMechanismConstants.SHOOTER_ANGLE_ENDPOINT_TOLERANCE
            : commandedPosition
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

  @Override
  public boolean captureCurrentPositionAsMinimum() {
    StatusCode refreshStatus = BaseStatusSignal.refreshAll(absolutePosition);
    double absoluteRotations = absolutePosition.getValueAsDouble();
    if (!refreshStatus.isOK()
        || !absolutePosition.getStatus().isOK()
        || !Double.isFinite(absoluteRotations)) {
      return false;
    }

    jogDirection = 0.0;
    lastUpdateTimeSeconds = Timer.getFPGATimestamp();
    minimumAbsolutePositionRotations = normalizeAbsoluteRotations(absoluteRotations);
    minimumCalibrated = true;
    commandedPosition = FuelMechanismConstants.SHOOTER_ANGLE_FULLY_RETRACTED_POSITION;
    outputActivated = false;
    leftActuator.setDisabled();
    rightActuator.setDisabled();
    Preferences.setDouble(
        FuelMechanismConstants.SHOOTER_ANGLE_MINIMUM_ABSOLUTE_POSITION_PREFERENCE_KEY,
        minimumAbsolutePositionRotations);
    Preferences.setDouble(
        FuelMechanismConstants.SHOOTER_ANGLE_POSITION_PREFERENCE_KEY, commandedPosition);
    return true;
  }

  @Override
  public boolean captureCurrentPositionAsMaximum() {
    StatusCode refreshStatus = BaseStatusSignal.refreshAll(absolutePosition);
    double absoluteRotations = absolutePosition.getValueAsDouble();
    if (!refreshStatus.isOK()
        || !absolutePosition.getStatus().isOK()
        || !Double.isFinite(absoluteRotations)) {
      return false;
    }

    jogDirection = 0.0;
    lastUpdateTimeSeconds = Timer.getFPGATimestamp();
    maximumAbsolutePositionRotations = normalizeAbsoluteRotations(absoluteRotations);
    maximumCalibrated = true;
    commandedPosition = FuelMechanismConstants.SHOOTER_ANGLE_FULLY_EXTENDED_POSITION;
    outputActivated = false;
    leftActuator.setDisabled();
    rightActuator.setDisabled();
    Preferences.setDouble(
        FuelMechanismConstants.SHOOTER_ANGLE_MAXIMUM_ABSOLUTE_POSITION_PREFERENCE_KEY,
        maximumAbsolutePositionRotations);
    Preferences.setDouble(
        FuelMechanismConstants.SHOOTER_ANGLE_POSITION_PREFERENCE_KEY, commandedPosition);
    return true;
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

  static double normalizeAbsoluteRotations(double rotations) {
    return rotations - Math.floor(rotations);
  }

  static double calculateEncoderDeltaFromMinimumRotations(
      double normalizedPositionRotations, double normalizedMinimumRotations) {
    return MathUtil.inputModulus(
        normalizedPositionRotations - normalizedMinimumRotations, -0.5, 0.5);
  }

  static boolean isCalibrationSpanValid(double calibrationSpanRotations) {
    return Double.isFinite(calibrationSpanRotations)
        && Math.abs(calibrationSpanRotations)
            >= FuelMechanismConstants.SHOOTER_ANGLE_CALIBRATION_MIN_SPAN_ROTATIONS
        && Math.abs(calibrationSpanRotations) < 0.5;
  }

  static double calculateUnboundedCalibratedPosition(
      double normalizedPositionRotations,
      double normalizedMinimumRotations,
      double normalizedMaximumRotations) {
    double calibrationSpanRotations =
        calculateEncoderDeltaFromMinimumRotations(
            normalizedMaximumRotations, normalizedMinimumRotations);
    if (!isCalibrationSpanValid(calibrationSpanRotations)) {
      return Double.NaN;
    }
    return calculateEncoderDeltaFromMinimumRotations(
            normalizedPositionRotations, normalizedMinimumRotations)
        / calibrationSpanRotations;
  }

  static double clampAndSnapCalibratedPosition(double unboundedPosition) {
    if (!Double.isFinite(unboundedPosition)) {
      return Double.NaN;
    }
    double clamped = MathUtil.clamp(unboundedPosition, 0.0, 1.0);
    if (clamped <= FuelMechanismConstants.SHOOTER_ANGLE_ENDPOINT_TOLERANCE) {
      return 0.0;
    }
    if (clamped >= 1.0 - FuelMechanismConstants.SHOOTER_ANGLE_ENDPOINT_TOLERANCE) {
      return 1.0;
    }
    return clamped;
  }

  static double scaleCalibratedFractionToPosition(double calibratedFraction) {
    return FuelMechanismConstants.SHOOTER_ANGLE_FULLY_RETRACTED_POSITION
        + calibratedFraction
            * (FuelMechanismConstants.SHOOTER_ANGLE_FULLY_EXTENDED_POSITION
                - FuelMechanismConstants.SHOOTER_ANGLE_FULLY_RETRACTED_POSITION);
  }
}
