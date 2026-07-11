package frc.robot.subsystems.fuel;

/** Hardware boundary for the Fuel intake roller. */
public interface IntakeIO {
  default void runForward() {}

  default void runReverse() {}

  default void stop() {}

  default boolean isHardwareBound() {
    return false;
  }

  /** Safe placeholder used until the intake motor and CAN ID are known. */
  final class Noop implements IntakeIO {}
}
