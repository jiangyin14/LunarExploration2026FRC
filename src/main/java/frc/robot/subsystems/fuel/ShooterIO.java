package frc.robot.subsystems.fuel;

/** Hardware boundary for the Fuel shooter flywheel motor or motor group. */
public interface ShooterIO {
  /** Advances time-dependent hardware output such as the shooter power ramp. */
  default void updateOutputs() {}

  default void runForward() {}

  default void runReverse() {}

  default void stop() {}

  default boolean isHardwareBound() {
    return false;
  }

  default double getTargetDutyCycle() {
    return 0.0;
  }

  default double getAppliedDutyCycle() {
    return 0.0;
  }

  default String getMotorModel() {
    return "Unbound";
  }

  /** Safe placeholder for simulation or robots without shooter hardware. */
  final class Noop implements ShooterIO {}
}
