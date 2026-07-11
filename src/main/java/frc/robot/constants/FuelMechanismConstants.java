package frc.robot.constants;

public final class FuelMechanismConstants {
  public static final double SHOOTER_DUTY_CYCLE = 0.70;
  public static final double SHOOTER_FORWARD_DUTY_CYCLE = -SHOOTER_DUTY_CYCLE;
  public static final double SHOOTER_REVERSE_DUTY_CYCLE = SHOOTER_DUTY_CYCLE;
  public static final double SHOOTER_RAMP_TIME_SECONDS = 0.80;
  public static final double SHOOTER_SUPPLY_CURRENT_LIMIT_AMPS = 20.0;
  public static final double SHOOTER_STATOR_CURRENT_LIMIT_AMPS = 40.0;

  private FuelMechanismConstants() {}
}
