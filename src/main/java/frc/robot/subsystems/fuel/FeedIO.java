package frc.robot.subsystems.fuel;

/** Hardware boundary for the lower Fuel feed motor. */
public interface FeedIO {
  default void runForward() {}

  default void runReverse() {}

  default void stop() {}

  default boolean isHardwareBound() {
    return false;
  }

  /** Safe placeholder used until the feed motor and CAN ID are known. */
  final class Noop implements FeedIO {}
}
