package frc.robot.constants;

public final class CanIdConstants {
  /** Empty bus name means the roboRIO onboard CAN bus, shown as "rio" in Phoenix Tuner X. */
  public static final String SWERVE_CAN_BUS = "";
  public static final String MECHANISM_CAN_BUS = "";

  public static final int PIGEON = 0;

  public static final int LF_TURN = 1;
  public static final int LF_FB = 2;
  public static final int RF_TURN = 3;
  public static final int RF_FB = 4;
  public static final int LB_TURN = 5;
  public static final int LB_FB = 6;
  public static final int RB_TURN = 7;
  public static final int RB_FB = 8;

  public static final int INTAKE = 10;
  public static final int SHOOTER_S1 = 11;
  public static final int SHOOTER_S2 = 12;
  public static final int SHOOTER_S3 = 13;
  public static final int FEEDER_H = 21;
  public static final int FEEDER_V = 22;
  public static final int INTAKE_F = 24;
  public static final int SHOOTER_ANGLE_ENCODER = 30;

  public static final int LF_ENCODER = 1;
  public static final int RF_ENCODER = 2;
  public static final int LB_ENCODER = 3;
  public static final int RB_ENCODER = 4;

  public static final int FRONT_LEFT_DRIVE = LF_FB;
  public static final int FRONT_LEFT_STEER = LF_TURN;
  public static final int FRONT_LEFT_ENCODER = LF_ENCODER;

  public static final int FRONT_RIGHT_DRIVE = RF_FB;
  public static final int FRONT_RIGHT_STEER = RF_TURN;
  public static final int FRONT_RIGHT_ENCODER = RF_ENCODER;

  public static final int BACK_LEFT_DRIVE = LB_FB;
  public static final int BACK_LEFT_STEER = LB_TURN;
  public static final int BACK_LEFT_ENCODER = LB_ENCODER;

  public static final int BACK_RIGHT_DRIVE = RB_FB;
  public static final int BACK_RIGHT_STEER = RB_TURN;
  public static final int BACK_RIGHT_ENCODER = RB_ENCODER;

  private CanIdConstants() {}
}
