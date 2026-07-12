package frc.robot.subsystems.fuel;

/** Hardware boundary for the linear actuator controlling the shooter angle. */
public interface ShooterAngleIO {
  final class Inputs {
    public boolean hardwareBound;
    public boolean fullyExtended;
    public boolean fullyRetracted;
    public double position = Double.NaN;
    public double commandedPosition = Double.NaN;
    public double absolutePositionRotations = Double.NaN;
  }

  default void updateInputs(Inputs inputs) {}

  /** Extend the actuator, which lowers the shooter launch angle. */
  default void extend() {}

  /** Retract the actuator, which raises the shooter launch angle. */
  default void retract() {}

  default void stop() {}

  /** Safe placeholder used until the actuator and its sensors are known. */
  final class Noop implements ShooterAngleIO {}
}
