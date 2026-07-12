package frc.robot.subsystems.fuel;

/** Hardware boundary for the Fuel intake roller. */
public interface IntakeIO {
  default void runForward() {}

  default void runReverse() {}

  default void stop() {}

  default boolean isHardwareBound() {
    return false;
  }

  default double getAppliedDutyCycle() {
    return 0.0;
  }

  default String getMotorModel() {
    return "Unbound";
  }

  /** Safe placeholder for simulation or robots without intake hardware. */
  final class Noop implements IntakeIO {}
}
