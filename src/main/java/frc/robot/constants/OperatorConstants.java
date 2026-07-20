package frc.robot.constants;

public final class OperatorConstants {
  public static final int DRIVER_CONTROLLER_PORT = 2;
  public static final int OPERATOR_CONTROLLER_PORT = 3;
  public static final double JOYSTICK_DEADBAND = 0.08;
  public static final double DRIVER_ENABLE_TRIGGER_THRESHOLD = 0.25;
  public static final double OPERATOR_AIM_TRIGGER_THRESHOLD = 0.25;
  public static final double OPERATOR_SHOOT_TRIGGER_THRESHOLD = 0.25;
  public static final double OPERATOR_AIM_MAX_ANGULAR_RATE_RADIANS_PER_SECOND =
      Math.toRadians(90.0);
  public static final boolean USE_VISION_SUBSYSTEM = true;
  public static final boolean USE_VISION_POSE_FUSION = false;
  public static final double DRIVE_RAMP_TIME_SECONDS = 1.0;
  public static final double ROTATION_RAMP_TIME_SECONDS = 0.8;
  public static final double HEADING_HOLD_KP = 4.5;
  public static final double HEADING_HOLD_KI = 0.0;
  public static final double HEADING_HOLD_KD = 0.15;
  public static final double TEST_DRIVE_MAX_SPEED_METERS_PER_SECOND = 0.35;
  public static final double TEST_DRIVE_MAX_ANGULAR_RATE_RADIANS_PER_SECOND = 0.50;
  public static final double TEST_GYRO_SPIN_RATE_RADIANS_PER_SECOND = Math.toRadians(18.0);
  public static final double TEST_GYRO_SPIN_HEADING_KP = 4.0;
  public static final double TEST_GYRO_SPIN_HEADING_KD = 0.12;
  public static final double TEST_GYRO_SPIN_MAX_CORRECTION_RADIANS_PER_SECOND =
      Math.toRadians(12.0);
  public static final double SINGLE_MOTOR_TEST_DEFAULT_VOLTS = 0.25;
  public static final double SINGLE_MOTOR_TEST_MAX_ABS_VOLTS = 0.75;
  
  private OperatorConstants() {}
}
