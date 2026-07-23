package frc.robot.constants;

public final class FuelMechanismConstants {
  public static final double SHOOTER_DUTY_CYCLE = 0.47;
  public static final double SHOOTER_FORWARD_DUTY_CYCLE = -SHOOTER_DUTY_CYCLE;
  public static final double SHOOTER_REVERSE_DUTY_CYCLE = SHOOTER_DUTY_CYCLE;
  public static final double SHOOTER_RAMP_TIME_SECONDS = 0.80;
  public static final double SHOOTER_FEED_DELAY_SECONDS = 2.0;
  public static final double SHOOTER_SUPPLY_CURRENT_LIMIT_AMPS = 20.0;
  public static final double SHOOTER_STATOR_CURRENT_LIMIT_AMPS = 40.0;

  /** Keep false while the burned Falcon 500 intake roller is absent from CAN ID 10. */
  public static final boolean INTAKE_ROLLER_CAN_ENABLED = false;
  public static final double INTAKE_FORWARD_DUTY_CYCLE = 1.00;
  public static final double INTAKE_REVERSE_DUTY_CYCLE = -1.00;
  public static final double INTAKE_RAMP_TIME_SECONDS = 0.80;
  public static final double INTAKE_OUTPUT_SIGN = -1.0;
  public static final boolean INTAKE_ENABLE_FOC = true;
  public static final double INTAKE_SUPPLY_CURRENT_LIMIT_AMPS = 45.0;
  public static final double INTAKE_SUPPLY_CURRENT_LOWER_LIMIT_AMPS = 30.0;
  public static final double INTAKE_SUPPLY_CURRENT_LOWER_TIME_SECONDS = 0.50;
  public static final double INTAKE_STATOR_CURRENT_LIMIT_AMPS = 60.0;

  public static final double INTAKE_F_DEPLOY_DUTY_CYCLE = 0.05;
  public static final double INTAKE_F_RETRACT_DUTY_CYCLE = -0.05;
  public static final double INTAKE_F_OUTPUT_SIGN = 1.0;
  public static final boolean INTAKE_F_ENABLE_FOC = true;
  public static final double INTAKE_F_SUPPLY_CURRENT_LIMIT_AMPS = 20.0;
  public static final double INTAKE_F_STATOR_CURRENT_LIMIT_AMPS = 40.0;

  public static final double FEEDER_FORWARD_DUTY_CYCLE = 1.00;
  public static final double FEEDER_REVERSE_DUTY_CYCLE = -1.00;
  public static final double FEEDER_V_RAMP_START_DUTY_CYCLE = 0.10;
  public static final double FEEDER_V_RAMP_MIDDLE_DUTY_CYCLE = 0.40;
  public static final double FEEDER_V_RAMP_FINAL_DUTY_CYCLE = 1.00;
  public static final double FEEDER_V_RAMP_STAGE_SECONDS = 0.30;
  public static final double FEEDER_H_JAM_CLEAR_DUTY_CYCLE = 0.30;
  public static final double FEEDER_H_JAM_CLEAR_PERIOD_SECONDS = 1.0;
  public static final double FEEDER_V_PULSE_DUTY_CYCLE = 0.50;
  public static final double FEEDER_V_PULSE_SECONDS = 0.35;
  public static final double FEEDER_H_OUTPUT_SIGN = 1.0;
  public static final double FEEDER_V_OUTPUT_SIGN = -1.0;
  public static final boolean FEEDER_ENABLE_FOC = true;
  public static final double FEEDER_SUPPLY_CURRENT_LIMIT_AMPS = 45.0;
  public static final double FEEDER_SUPPLY_CURRENT_LOWER_LIMIT_AMPS = 30.0;
  public static final double FEEDER_SUPPLY_CURRENT_LOWER_TIME_SECONDS = 0.50;
  public static final double FEEDER_STATOR_CURRENT_LIMIT_AMPS = 60.0;

  public static final int SHOOTER_ANGLE_LEFT_PWM_PORT = 8;
  public static final int SHOOTER_ANGLE_RIGHT_PWM_PORT = 9;
  public static final int SHOOTER_ANGLE_MIN_PULSE_MICROSECONDS = 1000;
  public static final int SHOOTER_ANGLE_MAX_PULSE_MICROSECONDS = 2000;
  public static final double SHOOTER_ANGLE_FULLY_RETRACTED_POSITION = 0.0;
  public static final double SHOOTER_ANGLE_FULLY_EXTENDED_POSITION = 1.0;
  public static final double SHOOTER_ANGLE_INITIAL_POSITION = 0.0;
  public static final double SHOOTER_ANGLE_JOG_RATE_PER_SECOND = 0.10;
  public static final double SHOOTER_ANGLE_MAX_UPDATE_SECONDS = 0.05;
  public static final double SHOOTER_ANGLE_ENDPOINT_TOLERANCE = 0.01;
  public static final double SHOOTER_ANGLE_CALIBRATION_MIN_SPAN_ROTATIONS = 1.0 / 360.0;
  public static final double SHOOTER_ANGLE_CALIBRATED_RANGE_TOLERANCE = 0.02;
  public static final String SHOOTER_ANGLE_POSITION_PREFERENCE_KEY =
      "Fuel/ShooterAngle/CommandedPosition";
  public static final String SHOOTER_ANGLE_MINIMUM_ABSOLUTE_POSITION_PREFERENCE_KEY =
      "Fuel/ShooterAngle/Calibration/MinAbsoluteRotations";
  public static final String SHOOTER_ANGLE_MAXIMUM_ABSOLUTE_POSITION_PREFERENCE_KEY =
      "Fuel/ShooterAngle/Calibration/MaxAbsoluteRotations";

  private FuelMechanismConstants() {}
}
