package frc.robot.subsystems.fuel;

/** Hardware boundary for the lower Fuel feed motor. */
public interface FeedIO extends PhoenixProIO {
  default void runForward() {}

  /** Runs Feeder-H forward at its configured output and Feeder-V at the requested ramp output. */
  default void runForward(double verticalDutyCycle) {
    runForward();
  }

  default void runReverse() {}

  /** Runs only Feeder-H; Feeder-V must remain stopped. */
  default void runHorizontalOnly(double dutyCycle) {}

  /** Runs only Feeder-V; Feeder-H must remain stopped. */
  default void runVerticalOnly(double dutyCycle) {}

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
