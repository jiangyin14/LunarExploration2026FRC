package frc.robot.subsystems.fuel;

/** Hardware boundary for the Fuel intake roller. */
public interface IntakeIO extends PhoenixProIO {
  /** Advances time-dependent hardware output such as the intake power ramp. */
  default void updateOutputs() {}

  default void runForward() {}

  default void runReverse() {}

  default void stop() {}

  default boolean isHardwareBound() {
    return false;
  }

  default boolean isConnected() {
    return false;
  }

  default String getHardwareStatus() {
    return isConnected() ? "ONLINE" : "OFFLINE";
  }

  default double getAppliedDutyCycle() {
    return 0.0;
  }

  default double getTargetDutyCycle() {
    return 0.0;
  }

  default String getMotorModel() {
    return "Unbound";
  }

  /** Safe placeholder for simulation or robots without intake hardware. */
  final class Noop implements IntakeIO {}

  /** Preserves intake commands while intentionally generating no CAN traffic. */
  final class Disconnected implements IntakeIO {
    private final String reason;

    public Disconnected(String reason) {
      this.reason = reason;
    }

    @Override
    public String getMotorModel() {
      return "Falcon 500 (CAN ID 10)";
    }

    @Override
    public String getHardwareStatus() {
      return reason;
    }
  }
}
