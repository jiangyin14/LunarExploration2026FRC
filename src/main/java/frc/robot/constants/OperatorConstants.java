package frc.robot.constants;

public final class OperatorConstants {
  public static final int DRIVER_CONTROLLER_PORT = 2;
  public static final double JOYSTICK_DEADBAND = 0.08;
  public static final boolean REQUIRE_DRIVER_ENABLE_TRIGGER_FOR_DRIVE = true;
  public static final double DRIVER_ENABLE_TRIGGER_THRESHOLD = 0.25;
  public static final boolean USE_GYRO_ASSISTED_DRIVE = false;
  public static final boolean USE_VISION_SUBSYSTEM = true;
  public static final boolean USE_VISION_POSE_FUSION = false;
  public static final double DRIVE_RAMP_TIME_SECONDS = 2.5;
  public static final double ROTATION_RAMP_TIME_SECONDS = 2.0;
  public static final double TRANSLATION_DIRECTION_RAMP_RATE_RADIANS_PER_SECOND =
      Math.toRadians(160.0);
  public static final double TRANSLATION_DIRECTION_MIN_SPEED_METERS_PER_SECOND = 0.05;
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
