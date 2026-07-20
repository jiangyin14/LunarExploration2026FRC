package frc.robot.subsystems.fuel;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.BooleanSupplier;

/** Controls the shooter angle actuator with semantic extend/retract commands. */
public class ShooterAngleSubsystem extends SubsystemBase {
  public enum Motion {
    STOPPED,
    EXTENDING_LOWER_ANGLE,
    RETRACTING_HIGHER_ANGLE
  }

  private final ShooterAngleIO io;
  private final BooleanSupplier outputEnabledSupplier;
  private final ShooterAngleIO.Inputs inputs = new ShooterAngleIO.Inputs();
  private Motion motion = Motion.STOPPED;
  private String lastCalibrationResult = "NOT_REQUESTED";

  public ShooterAngleSubsystem(ShooterAngleIO io) {
    this(io, () -> true);
  }

  public ShooterAngleSubsystem(ShooterAngleIO io, BooleanSupplier outputEnabledSupplier) {
    this.io = io;
    this.outputEnabledSupplier = outputEnabledSupplier;
    applyMotion();
  }

  public void beginLoweringAngle() {
    setMotion(Motion.EXTENDING_LOWER_ANGLE);
  }

  public void beginRaisingAngle() {
    setMotion(inputs.fullyRetracted ? Motion.STOPPED : Motion.RETRACTING_HIGHER_ANGLE);
  }

  public void stop() {
    setMotion(Motion.STOPPED);
  }

  public Motion getMotion() {
    return motion;
  }

  /** Capture the current encoder position as the minimum while the robot is disabled. */
  public void captureCurrentPositionAsMinimum() {
    if (!DriverStation.isDisabled()) {
      lastCalibrationResult = "REJECTED_ROBOT_ENABLED";
      return;
    }

    stop();
    lastCalibrationResult =
        io.captureCurrentPositionAsMinimum()
            ? "SUCCESS_MINIMUM"
            : "FAILED_MINIMUM_ENCODER_INVALID";
  }

  /** Capture the current encoder position as the maximum while the robot is disabled. */
  public void captureCurrentPositionAsMaximum() {
    if (!DriverStation.isDisabled()) {
      lastCalibrationResult = "REJECTED_ROBOT_ENABLED";
      return;
    }

    stop();
    lastCalibrationResult =
        io.captureCurrentPositionAsMaximum()
            ? "SUCCESS_MAXIMUM"
            : "FAILED_MAXIMUM_ENCODER_INVALID";
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);

    boolean outputEnabled =
        DriverStation.isTeleopEnabled() && outputEnabledSupplier.getAsBoolean();
    if (!outputEnabled && motion != Motion.STOPPED) {
      stop();
    } else if (motion == Motion.RETRACTING_HIGHER_ANGLE && inputs.fullyRetracted) {
      stop();
    }

    SmartDashboard.putString("Fuel/ShooterAngle/Motion", motion.name());
    SmartDashboard.putBoolean("Fuel/ShooterAngle/GlobalEnable", outputEnabled);
    SmartDashboard.putBoolean("Fuel/ShooterAngle/HardwareBound", inputs.hardwareBound);
    SmartDashboard.putBoolean(
        "Fuel/ShooterAngle/CANcoderValid", inputs.absolutePositionValid);
    SmartDashboard.putBoolean("Fuel/ShooterAngle/FullyExtended", inputs.fullyExtended);
    SmartDashboard.putBoolean("Fuel/ShooterAngle/FullyRetracted", inputs.fullyRetracted);
    SmartDashboard.putNumber("Fuel/ShooterAngle/Position", inputs.position);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/CommandedPosition", inputs.commandedPosition);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/CANcoderAbsoluteRotations", inputs.absolutePositionRotations);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/CANcoderNormalizedRotations",
        inputs.normalizedAbsolutePositionRotations);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/CANcoderNormalizedDegrees",
        inputs.normalizedAbsolutePositionRotations * 360.0);
    SmartDashboard.putBoolean(
        "Fuel/ShooterAngle/MinimumCalibrated", inputs.minimumCalibrated);
    SmartDashboard.putBoolean(
        "Fuel/ShooterAngle/MaximumCalibrated", inputs.maximumCalibrated);
    SmartDashboard.putBoolean(
        "Fuel/ShooterAngle/CalibrationValid", inputs.calibrationValid);
    SmartDashboard.putBoolean(
        "Fuel/ShooterAngle/MeasuredPositionValid", inputs.measuredPositionValid);
    SmartDashboard.putBoolean(
        "Fuel/ShooterAngle/PositionInCalibratedRange",
        inputs.positionInCalibratedRange);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/MinimumAbsoluteRotations",
        inputs.minimumAbsolutePositionRotations);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/MaximumAbsoluteRotations",
        inputs.maximumAbsolutePositionRotations);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/CalibrationSpanRotations",
        inputs.calibrationSpanRotations);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/CalibrationSpanDegrees", inputs.calibrationSpanDegrees);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/MeasuredPosition", inputs.measuredPosition);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/MeasuredPositionPercent", inputs.measuredPositionPercent);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/CANcoderDeltaFromMinimumRotations",
        inputs.encoderDeltaFromMinimumRotations);
    SmartDashboard.putNumber(
        "Fuel/ShooterAngle/CANcoderDeltaFromMinimumDegrees",
        inputs.encoderDeltaFromMinimumDegrees);
    String calibrationState;
    if (inputs.calibrationValid) {
      calibrationState = "CALIBRATED";
    } else if (inputs.minimumCalibrated && inputs.maximumCalibrated) {
      calibrationState = "INVALID_ENDPOINT_SPAN";
    } else if (inputs.minimumCalibrated) {
      calibrationState = "MINIMUM_SET_NEEDS_MAXIMUM";
    } else if (inputs.maximumCalibrated) {
      calibrationState = "MAXIMUM_SET_NEEDS_MINIMUM";
    } else {
      calibrationState = "UNCALIBRATED";
    }
    SmartDashboard.putString("Fuel/ShooterAngle/CalibrationState", calibrationState);
    SmartDashboard.putString(
        "Fuel/ShooterAngle/LastCalibrationResult", lastCalibrationResult);
    SmartDashboard.putString(
        "Fuel/ShooterAngle/CalibrationStatus",
        calibrationState + " | " + lastCalibrationResult);
  }

  private void setMotion(Motion newMotion) {
    motion = newMotion;
    applyMotion();
  }

  private void applyMotion() {
    switch (motion) {
      case EXTENDING_LOWER_ANGLE -> io.extend();
      case RETRACTING_HIGHER_ANGLE -> io.retract();
      case STOPPED -> io.stop();
    }
  }
}
