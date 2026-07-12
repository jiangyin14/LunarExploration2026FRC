package frc.robot.constants;

public final class FuelMechanismConstants {
  public static final double SHOOTER_DUTY_CYCLE = 0.70;
  public static final double SHOOTER_FORWARD_DUTY_CYCLE = -SHOOTER_DUTY_CYCLE;
  public static final double SHOOTER_REVERSE_DUTY_CYCLE = SHOOTER_DUTY_CYCLE;
  public static final double SHOOTER_RAMP_TIME_SECONDS = 0.80;
  public static final double SHOOTER_FEED_DELAY_SECONDS = 2.0;
  public static final double SHOOTER_SUPPLY_CURRENT_LIMIT_AMPS = 20.0;
  public static final double SHOOTER_STATOR_CURRENT_LIMIT_AMPS = 40.0;

  public static final double INTAKE_FORWARD_DUTY_CYCLE = 0.70;
  public static final double INTAKE_REVERSE_DUTY_CYCLE = -0.30;
  public static final double INTAKE_OUTPUT_SIGN = -1.0;
  public static final double INTAKE_SUPPLY_CURRENT_LIMIT_AMPS = 20.0;
  public static final double INTAKE_STATOR_CURRENT_LIMIT_AMPS = 40.0;

  public static final double FEEDER_FORWARD_DUTY_CYCLE = 0.75;
  public static final double FEEDER_REVERSE_DUTY_CYCLE = -0.30;
  public static final double FEEDER_H_OUTPUT_SIGN = 1.0;
  public static final double FEEDER_V_OUTPUT_SIGN = -1.0;
  public static final double FEEDER_SUPPLY_CURRENT_LIMIT_AMPS = 20.0;
  public static final double FEEDER_STATOR_CURRENT_LIMIT_AMPS = 40.0;

  public static final int SHOOTER_ANGLE_LEFT_PWM_PORT = 8;
  public static final int SHOOTER_ANGLE_RIGHT_PWM_PORT = 9;
  public static final int SHOOTER_ANGLE_MIN_PULSE_MICROSECONDS = 1000;
  public static final int SHOOTER_ANGLE_MAX_PULSE_MICROSECONDS = 2000;
  public static final double SHOOTER_ANGLE_FULLY_RETRACTED_POSITION = 0.0;
  public static final double SHOOTER_ANGLE_FULLY_EXTENDED_POSITION = 1.0;

  private FuelMechanismConstants() {}
}
