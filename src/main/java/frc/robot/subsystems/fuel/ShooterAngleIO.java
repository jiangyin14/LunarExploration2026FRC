package frc.robot.subsystems.fuel;

/** Hardware boundary for the linear actuator controlling the shooter angle. */
public interface ShooterAngleIO {
  final class Inputs {
    public boolean hardwareBound;
    public boolean absolutePositionValid;
    public boolean fullyExtended;
    public boolean fullyRetracted;
    public boolean minimumCalibrated;
    public boolean maximumCalibrated;
    public boolean calibrationValid;
    public boolean measuredPositionValid;
    public boolean positionInCalibratedRange;
    public double position = Double.NaN;
    public double commandedPosition = Double.NaN;
    public double absolutePositionRotations = Double.NaN;
    public double normalizedAbsolutePositionRotations = Double.NaN;
    public double minimumAbsolutePositionRotations = Double.NaN;
    public double maximumAbsolutePositionRotations = Double.NaN;
    public double calibrationSpanRotations = Double.NaN;
    public double calibrationSpanDegrees = Double.NaN;
    public double measuredPosition = Double.NaN;
    public double measuredPositionPercent = Double.NaN;
    public double encoderDeltaFromMinimumRotations = Double.NaN;
    public double encoderDeltaFromMinimumDegrees = Double.NaN;
  }

  default void updateInputs(Inputs inputs) {}

  /** Extend the actuator, which lowers the shooter launch angle. */
  default void extend() {}

  /** Retract the actuator, which raises the shooter launch angle. */
  default void retract() {}

  default void stop() {}

  /** Save the current absolute encoder position as the fully retracted minimum. */
  default boolean captureCurrentPositionAsMinimum() {
    return false;
  }

  /** Save the current absolute encoder position as the fully extended maximum. */
  default boolean captureCurrentPositionAsMaximum() {
    return false;
  }

  /** Safe placeholder used until the actuator and its sensors are known. */
  final class Noop implements ShooterAngleIO {}
}
