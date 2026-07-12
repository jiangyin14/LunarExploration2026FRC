package frc.robot.subsystems.fuel;

/** Hardware boundary for the lower Fuel feed motor. */
public interface FeedIO {
  default void runForward() {}

  default void runReverse() {}

  default void stop() {}

  default boolean isHardwareBound() {
    return false;
  }

  default double getHorizontalAppliedDutyCycle() {
    return 0.0;
  }

  default double getVerticalAppliedDutyCycle() {
    return 0.0;
  }

  default String getMotorModel() {
    return "Unbound";
  }

  /** Safe placeholder for simulation or robots without feed hardware. */
  final class Noop implements FeedIO {}
}
