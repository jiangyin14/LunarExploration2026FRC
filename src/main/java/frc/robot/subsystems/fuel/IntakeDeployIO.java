package frc.robot.subsystems.fuel;

/** Hardware boundary for the chain-driven Intake-F deployment motor. */
public interface IntakeDeployIO extends PhoenixProIO {
  default void deploy() {}

  default void retract() {}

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

  /** Safe placeholder for simulation or robots without deployment hardware. */
  final class Noop implements IntakeDeployIO {}
}
