package frc.robot.subsystems.fuel;

/** Common Phoenix Pro status exposed by mechanism hardware implementations. */
public interface PhoenixProIO {
  default int getProDeviceCount() {
    return 0;
  }

  default int getProLicensedDeviceCount() {
    return 0;
  }

  default boolean isFocRequested() {
    return false;
  }

  default boolean hasUnlicensedFeatureFault() {
    return false;
  }
}
